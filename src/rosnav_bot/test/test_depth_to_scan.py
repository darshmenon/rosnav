import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from depth_to_scan import decode_depth, depth_to_ranges, unknown_bins  # noqa: E402

W, H, FX = 320, 240, 160.0
KW = dict(fx=FX, fy=FX, cx=W / 2, cy=H / 2, stride=1)


def _wall(dist):
    return np.full((H, W), dist, dtype=np.float32)


def test_flat_floor_is_not_an_obstacle():
    # camera 0.5 m up, pitched 20 deg down: build the depth image of a flat floor
    h, pitch = 0.5, math.radians(20)
    v = np.arange(H)[:, None].repeat(W, 1)
    ray = (v - H / 2) / FX                       # optical y/z of each ray
    denom = ray * math.cos(pitch) + math.sin(pitch)
    z = np.where(denom > 1e-3, h / np.maximum(denom, 1e-3), 0.0).astype(np.float32)
    z[z > 8] = 0
    r, _ = depth_to_ranges(z, cam_height=h, pitch=pitch, **KW)
    assert np.isinf(r).all()


def test_wall_ahead_gives_range():
    r, c = depth_to_ranges(_wall(2.0), cam_height=0.15, pitch=0.0, **KW)
    assert np.isfinite(r).sum() > 100
    centre = r[len(r) // 2]
    assert abs(centre - 2.0) < 0.05


def test_obstacle_on_left_has_positive_bearing():
    d = np.zeros((H, W), dtype=np.float32)
    d[:, :60] = 1.5                              # image left = robot left
    r, _ = depth_to_ranges(d, cam_height=0.15, pitch=0.0, n_bins=100, **KW)
    hit = np.where(np.isfinite(r))[0]
    assert hit.size and hit.mean() > 50   # bins grow with + bearing (left)


def test_overhead_clutter_ignored():
    # camera mounted 3 m up: nothing above obstacle_max should survive
    r, _ = depth_to_ranges(_wall(2.0), cam_height=3.0, pitch=0.0, obstacle_max=0.9, **KW)
    assert np.isinf(r).all()


def test_decode_depth_formats():
    f = np.arange(6, dtype=np.float32).reshape(2, 3)
    assert decode_depth(f.tobytes(), 3, 2, 12, '32FC1').shape == (2, 3)
    u = np.full((2, 3), 2000, dtype=np.uint16)
    assert np.allclose(decode_depth(u.tobytes(), 3, 2, 6, '16UC1'), 2.0)
    assert decode_depth(b'', 0, 0, 0, 'rgb8') is None


def test_nan_region_is_unknown_but_inf_is_free():
    d = np.full((H, W), 3.0, dtype=np.float32)
    d[:, :80] = np.nan                           # glass on the image left
    d[:, 240:] = np.inf                          # nothing in range on the right = free
    u = unknown_bins(d, FX, W / 2, angle_min=-0.8, angle_max=0.8, n_bins=100)
    assert u[70:].sum() > 5 and u[:30].sum() == 0
    assert not u[:25].any()


def test_zero_depth_counts_as_unknown():
    d = np.zeros((H, W), dtype=np.float32)
    assert unknown_bins(d, FX, W / 2, angle_min=-0.8, angle_max=0.8, n_bins=50).any()
