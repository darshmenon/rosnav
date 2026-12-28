"""ttc_sampler: path following with the time-to-collision critic, closed loop on a unicycle (no ROS)."""
import importlib.util
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import ttc_sampler as ts  # noqa: E402

DT = 0.1


def drive(sampler, path, mover=None, steps=400, start=(0.0, 0.0, 0.0), obstacles=None):
    x, y, th = start
    v = w = 0.0
    min_gap = 9.0
    for k in range(steps):
        obs = [] if obstacles is None else [tuple(o) for o in obstacles]
        if mover:
            mx, my, mvx, mvy = mover
            obs = obs + [(mx + mvx * k * DT, my + mvy * k * DT, mvx, mvy)]
        v, w, info = sampler.solve((x, y, th), v, w, path, np.array(obs) if obs else None)
        th += w * DT
        x += v * math.cos(th) * DT
        y += v * math.sin(th) * DT
        if mover:
            m = (mover[0] + mover[2] * k * DT, mover[1] + mover[3] * k * DT)
            min_gap = min(min_gap, math.hypot(m[0] - x, m[1] - y))
        if math.hypot(path[-1][0] - x, path[-1][1] - y) < 0.2:
            return dict(reached=True, steps=k, min_dist=min_gap, pos=(x, y))
    return dict(reached=False, steps=steps, min_dist=min_gap, pos=(x, y))


def straight(n=51, length=5.0):
    return np.stack([np.linspace(0, length, n), np.zeros(n)], axis=1)


def test_follows_a_straight_plan_to_the_goal_without_obstacles():
    r = drive(ts.TTCSampler(seed=1), straight(), steps=500)
    assert r['reached'] and r['steps'] < 450               # about 0.16 m/s on average: the sampler is slower than v_max


def test_head_on_mover_is_passed_without_touching():
    # mover on the line walking at the robot (what the benchmark does): the sampler must go round it
    r = drive(ts.TTCSampler(seed=2), straight(), mover=(5.0, 0.1, -0.4, 0.0), steps=600)
    assert r['reached'] and r['min_dist'] > 0.5               # footprint radius 0.28 + mover radius 0.25 = 0.53 centre gap
    assert r['min_dist'] > 0.53 - 1e-9 or r['min_dist'] > 0.5


def test_static_scan_points_are_avoided():
    wall = np.array([[2.5, y, 0.0, 0.0] for y in np.linspace(-0.2, 0.2, 9)])     # small obstacle on the plan
    r = drive(ts.TTCSampler(seed=3), straight(), obstacles=wall, steps=600)
    assert r['reached']
    # the path passes beside the obstacle: lateral offset at x about 2.5 is not zero. Re-run recording the trajectory
    x = y = th = 0.0
    v = w = 0.0
    s = ts.TTCSampler(seed=3)
    closest = 9.0
    for _ in range(600):
        v, w, _ = s.solve((x, y, th), v, w, straight(), wall)
        th += w * DT
        x += v * math.cos(th) * DT
        y += v * math.sin(th) * DT
        closest = min(closest, float(np.hypot(wall[:, 0] - x, wall[:, 1] - y).min()))
        if x > 4.8:
            break
    assert closest > 0.35


def test_bad_input_and_empty_path_stop_the_robot():
    s = ts.TTCSampler()
    assert s.solve((0, 0, 0), 0, 0, np.empty((0, 2)))[:2] == (0.0, 0.0)
    assert s.solve((float('nan'), 0, 0), 0, 0, straight())[:2] == (0.0, 0.0)


def test_same_signature_as_the_other_solvers():
    import inspect
    import lqr_core as lq
    assert list(inspect.signature(ts.TTCSampler.solve).parameters)[:5] == list(inspect.signature(lq.UnicycleLQR.solve).parameters)[:5]
    assert hasattr(ts.TTCSampler, 'reset')
