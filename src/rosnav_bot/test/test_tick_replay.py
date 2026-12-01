"""tick_replay: recorded ticks replay to the same velocity; stall stretches are found."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import decentral_nav_node as dn  # noqa: E402
import tick_replay as tr  # noqa: E402


def _record(path, ctrl, n=12, stall_after=None):
    rec = tr.TickRecorder(path, ctrl, 'robot1', 0)
    rng = np.random.default_rng(0)
    hyst = dn.HeadingHysteresis()
    plan = np.stack([np.linspace(0, 4, 40), np.zeros(40)], 1)
    pos = np.array([[0.0, 0.0], [2.0, 0.4]])
    vel = np.zeros((2, 2))
    for k in range(n):
        vx, vy, info = dn.compute_velocity(ctrl, 0, pos, vel, plan, None, rng, 0.5, 1.0, [], ids=[0, 1])
        vx, vy, _ = hyst.update(vx, vy)
        v = 0.0 if (stall_after is not None and k >= stall_after) else float(np.hypot(vx, vy))
        rec.write(k * 0.1, pos, vel, plan, None, [], [0, 1], 0.5, 1.0, 0.0, 0.0, 0.0, (vx, vy), v, 0.0,
                  float(np.linalg.norm(plan[-1] - pos[0])), info['why'], info['reason'])
        pos = pos + np.array([[vx, vy], [0.0, 0.0]]) * 0.1
    rec.close()


def test_replay_matches_live(tmp_path):
    for ctrl in ('vo', 'mppi_prior'):
        p = str(tmp_path / f'{ctrl}.jsonl')
        _record(p, ctrl)
        r = tr.replay(p)
        assert r['n'] == 12 and r['mismatches'] == []


def test_stalls_found(tmp_path):
    p = str(tmp_path / 's.jsonl')
    _record(p, 'vo', n=40, stall_after=5)
    s = tr.stalls(p, min_ticks=20)
    assert len(s) == 1 and s[0]['first_tick'] == 5


def test_no_stall_when_moving(tmp_path):
    p = str(tmp_path / 'm.jsonl')
    _record(p, 'vo', n=30)
    assert tr.stalls(p, min_ticks=20) == []
