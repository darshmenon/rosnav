"""terrain_traversability must not block gently sloped ground seen through sparse lidar rings."""
import importlib.util
import math
import os

import numpy as np

_p = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'terrain_traversability.py')
_spec = importlib.util.spec_from_file_location('tt', _p)
tt = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tt)


def _ground(slope_deg, noise, rng):
    pts = []
    for el in np.deg2rad(np.arange(-10, 0, 2.0)):
        r = 0.25 / math.tan(-el)
        if r > 6:
            continue
        for az in np.linspace(0, 2 * math.pi, 900, endpoint=False):
            x, y = r * math.cos(az), r * math.sin(az)
            pts.append((x, y, -0.25 + math.tan(math.radians(slope_deg)) * x + rng.normal(0, noise)))
    return np.array(pts)


def test_gentle_ground_not_blocked():
    rng = np.random.default_rng(0)
    for slope in (0, 5, 10):
        bad, _ = tt.classify(_ground(slope, 0.02, rng), np.eye(3), 0.25, math.tan(math.radians(25)), 0.25)
        assert bad.mean() < 0.02


def test_wall_is_blocked():
    rng = np.random.default_rng(1)
    g = _ground(0, 0.0, rng)
    wall = np.array([(2.0 + 0.02 * i, 0.0, -0.25 + 0.05 * i) for i in range(20)])
    bad, _ = tt.classify(np.vstack([g, wall]), np.eye(3), 0.25, math.tan(math.radians(25)), 0.25)
    assert bad[-20:].all()


def test_sparse_far_apart_cells_do_not_fake_a_steep_slope():
    """Two cells whose lowest points are 1.2 m apart on a 10 deg ramp: rise 0.21 m over 1.2 m, but a cell-spacing
    (0.25 m) denominator would read 40 deg and block it."""
    a = (0.1, 0.0, 0.0)
    b = (0.1 + 1.2 * math.cos(0.0), 0.0, 1.2 * math.tan(math.radians(10)))
    p = np.array([a, b])
    # force them into adjacent cells: shift b into the next cell along x
    p[1, 0] = 0.30
    p[1, 2] = 0.2 * math.tan(math.radians(10))
    bad, _ = tt.classify(p, np.eye(3), 0.25, math.tan(math.radians(25)), 0.25)
    assert not bad.any()


def test_return_risk_is_graded_and_one_on_a_wall():
    import numpy as np
    xs, ys = np.meshgrid(np.arange(0, 3, 0.1), np.arange(-1, 1, 0.1))
    flat = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    bad, _, risk = tt.classify(flat, np.eye(3), 0.25, 0.47, 0.25, return_risk=True)
    assert not bad.any() and risk.max() < 0.2
    wall = flat.copy(); wall[wall[:, 0] > 1.5, 2] = 0.6
    bad, _, risk = tt.classify(wall, np.eye(3), 0.25, 0.47, 0.25, return_risk=True)
    assert bad.any() and risk.max() == 1.0
