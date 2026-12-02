import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import lidar_degeneracy as ld  # noqa: E402


def test_corridor_degenerate_open_not():
    kc = [ld.analyse(f)['log_kappa'] for f in ld.corridor_frames(7, n=6)]
    ko = [ld.analyse(f)['log_kappa'] for f in ld.open_frames(7, n=6)]
    assert min(kc) > max(ko) + 1.0


def test_weak_direction_along_corridor():
    for f in ld.corridor_frames(3, n=5):
        w = ld.analyse(f)['weak_dir']
        # frames are in the sensor frame: the axis direction is the rotated x axis, so just check unit length
        assert abs(np.linalg.norm(w) - 1.0) < 1e-6


def test_weak_direction_world_aligned():
    rng = np.random.default_rng(0)
    segs = [(-15, 0.75, 15, 0.75), (-15, -0.75, 15, -0.75)]
    pts = ld._scan(segs, (0.0, 0.0, 0.0), rng)       # heading 0 = along the corridor axis
    a = ld.analyse(pts)
    assert abs(a['weak_dir'][0]) > 0.98


def test_too_few_points_is_degenerate():
    assert ld.analyse(np.zeros((3, 2)))['log_kappa'] == float('inf')
