import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import traj_eval as te  # noqa: E402


def _traj(n=200, seed=0):
    t = np.linspace(0, 20, n)
    pos = np.column_stack([3 * np.cos(t / 3), 3 * np.sin(t / 3), 0.1 * t])
    yaw = t / 3 + np.pi / 2
    rot = np.array([te._yaw_to_rot(y) for y in yaw])
    return t, pos, rot


def _xform(tr, s=1.0, yaw=0.0, off=(0, 0, 0), noise=0.0, dt=0.0, seed=1):
    t, pos, rot = tr
    R = te._yaw_to_rot(yaw)
    p = s * (R @ pos.T).T + np.array(off)
    if noise:
        p = p + np.random.default_rng(seed).normal(0, noise, p.shape)
    return t + dt, p, np.array([R @ r for r in rot])


def test_identical():
    g = _traj()
    r = te.evaluate(g, g)
    assert r['ate']['rmse'] < 1e-9
    assert r['rpe']['trans']['rmse'] < 1e-9
    assert r['rpe']['rot']['rmse'] < 1e-6
    assert r['n_poses'] == 200


def test_rigid_offset_recovered():
    g = _traj()
    e = _xform(g, yaw=0.7, off=(5, -2, 1))
    assert te.evaluate(e, g, align_mode='none')['ate']['rmse'] > 1
    r = te.evaluate(e, g, align_mode='se3')
    assert r['ate']['rmse'] < 1e-6
    assert r['rpe']['rot']['max'] < 1e-3


def test_scaled_mono():
    g = _traj()
    e = _xform(g, s=0.4, yaw=0.3, off=(1, 1, 0))
    assert te.evaluate(e, g, align_mode='se3')['ate']['rmse'] > 0.1
    r = te.evaluate(e, g, align_mode='sim3')
    assert r['ate']['rmse'] < 1e-6
    assert r['scale'] == pytest.approx(1 / 0.4, rel=1e-6)


def test_noise_ate_matches_sigma():
    g = _traj(500)
    e = _xform(g, noise=0.05)
    r = te.evaluate(e, g)
    # 3D isotropic sigma -> RMSE ~ sigma*sqrt(3)
    assert 0.05 < r['ate']['rmse'] < 0.12
    assert r['ate']['max'] >= r['ate']['mean']


def test_time_offset():
    g = _traj()
    e = _xform(g, dt=0.53)
    with pytest.raises(te.TrajError):
        te.evaluate(e, g, max_diff=0.01)
    r = te.evaluate(e, g, max_diff=0.01, offset=-0.53)
    assert r['ate']['rmse'] < 1e-6


def test_too_few_poses():
    g = _traj(2)
    with pytest.raises(te.TrajError):
        te.evaluate(g, g)


def test_planar_yaw_only():
    g = _traj()
    g = (g[0], np.column_stack([g[1][:, :2], np.zeros(len(g[0]))]), g[2])
    e = _xform(g, yaw=-1.2, off=(2, 3, 0.5))
    r = te.evaluate(e, g, align_mode='yaw')
    assert r['ate']['rmse'] < 1e-6
    assert r['yaw_deg'] == pytest.approx(np.degrees(1.2), abs=1e-4)


def test_drift_grows_with_distance():
    g = _traj()
    t, p, R = g
    d = np.linspace(0, 1, len(t))[:, None] * np.array([[0.5, 0, 0]])
    r = te.evaluate((t, p + d, R), g, align_mode='none')
    segs = r['drift']['segments']
    assert len(segs) >= 4
    assert segs[-1]['mean_err'] > segs[0]['mean_err']
    assert r['drift']['drift_pct'] > 0


def test_files_and_cli(tmp_path, capsys):
    g = _traj(50)
    g = (g[0], np.column_stack([g[1][:, :2], np.zeros(50)]), g[2])
    tum = tmp_path / 'g.txt'
    csv = tmp_path / 'e.csv'
    with open(tum, 'w') as f:
        f.write('# header\n')
        for t, p, R in zip(*g):
            yaw = np.arctan2(R[1, 0], R[0, 0])
            q = (0, 0, np.sin(yaw / 2), np.cos(yaw / 2))
            f.write(f'{t} {p[0]} {p[1]} {p[2]} {q[0]} {q[1]} {q[2]} {q[3]}\n')
    with open(csv, 'w') as f:
        f.write('t,x,y,yaw\n')
        for t, p, R in zip(*g):
            f.write(f'{t},{p[0]},{p[1]},{np.arctan2(R[1, 0], R[0, 0])}\n')
    out = tmp_path / 'o.json'
    rc = te.main([str(csv), str(tum), '--align', 'yaw', '--json', str(out)])
    assert rc == 0
    assert json.load(open(out))['ate']['rmse'] < 1e-6
    assert 'ATE' in capsys.readouterr().out


def test_missing_file_graceful():
    assert te.main(['/nonexistent/a.txt', '/nonexistent/b.txt']) == 2
