"""stall_hunter: case generator and stall detection (compute_velocity is stubbed; no ROS, no sim)."""
import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
sh = pytest.importorskip('stall_hunter')


def test_make_case_shapes_and_ranges():
    rng = np.random.default_rng(0)
    for _ in range(100):
        c = sh.make_case(rng)
        assert 0.26 <= c['gd'] <= 1.6
        assert c['plan'].shape == (40, 2) and c['plan'][-1] == pytest.approx([c['gd'], 0.0])
        n = len(c['pos'])
        assert 1 <= n <= 3 and c['vel'].shape == (n, 2)
        assert (c['pos'][0] == 0).all()
        assert all(1 <= i < n for i in c['arrived'])
        for i in c['arrived']:
            assert (c['vel'][i] == 0).all()
        if c['corridor']:
            assert c['scan'] is not None and np.abs(c['scan'][:, 1]).max() == pytest.approx(0.75)
            assert (np.abs(c['pos'][1:, 1]) <= 0.5 + 1e-9).all()
        else:
            assert c['scan'] is None


def test_make_case_deterministic():
    a, b = sh.make_case(np.random.default_rng(5)), sh.make_case(np.random.default_rng(5))
    assert a['gd'] == b['gd'] and (a['pos'] == b['pos']).all()


def fake(speed):
    def cv(ctrl, i, pos, vel, plan, scan_xy=None, rng=None, arrived=None):
        return speed, 0.0, dict(reason='stub', blocked_cells=3)
    return cv


def test_hunt_flags_slow_cases(monkeypatch):
    monkeypatch.setattr(sh.dn, 'compute_velocity', fake(0.0))
    s = sh.hunt('vo', 10)
    assert len(s) == 10 and s[0]['reason'] == 'stub' and s[0]['speed'] == 0.0
    monkeypatch.setattr(sh.dn, 'compute_velocity', fake(0.2))
    assert sh.hunt('vo', 10) == []


def test_hunt_min_speed_threshold(monkeypatch):
    monkeypatch.setattr(sh.dn, 'compute_velocity', fake(0.05))
    assert sh.hunt('vo', 5, min_speed=0.03) == []
    assert len(sh.hunt('vo', 5, min_speed=0.1)) == 5


def test_run_case_returns_speed_norm(monkeypatch):
    monkeypatch.setattr(sh.dn, 'compute_velocity', lambda *a, **k: (3.0, 4.0, {'reason': 'x', 'blocked_cells': 0}))
    sp, info = sh.run_case('vo', sh.make_case(np.random.default_rng(0)), 0)
    assert sp == pytest.approx(5.0) and info['reason'] == 'x'


def test_main_writes_json(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(sh.dn, 'compute_velocity', fake(0.0))
    out = tmp_path / 'o.json'
    monkeypatch.setattr(sys, 'argv', ['x', '--n', '4', '--json', str(out)])
    sh.main()
    assert len(json.loads(out.read_text())) == 4
    assert '4/4 stalls' in capsys.readouterr().out


def test_real_controller_smoke():
    """Real compute_velocity runs on generated cases without raising and gives finite speeds."""
    rng = np.random.default_rng(1)
    for t in range(5):
        sp, _ = sh.run_case('vo', sh.make_case(rng), t)
        assert np.isfinite(sp)
