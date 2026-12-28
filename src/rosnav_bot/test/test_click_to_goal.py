import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from click_to_goal import click_to_map_goal, patch_depth, quat_to_rot  # noqa: E402

# optical frame (x right, y down, z forward) -> map when the camera looks along +x_map at the origin
ROT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
K = dict(fx=100.0, fy=100.0, cx=50.0, cy=50.0)


def test_centre_pixel_is_straight_ahead_minus_standoff():
    x, y, yaw = click_to_map_goal(50, 50, 3.0, cam_rot=ROT, cam_t=(0, 0, 0.2), robot_xy=(0, 0), standoff=0.5, **K)
    assert abs(x - 2.5) < 1e-9 and abs(y) < 1e-9 and abs(yaw) < 1e-9


def test_pixel_left_of_centre_is_positive_y():
    x, y, _ = click_to_map_goal(20, 50, 2.0, cam_rot=ROT, cam_t=(0, 0, 0), robot_xy=(0, 0), standoff=0.0, **K)
    assert y > 0.5 and abs(x - 2.0) < 1e-9


def test_out_of_range_or_missing_depth_gives_none():
    assert click_to_map_goal(50, 50, None, cam_rot=ROT, cam_t=(0, 0, 0), robot_xy=(0, 0), **K) is None
    assert click_to_map_goal(50, 50, 9.0, cam_rot=ROT, cam_t=(0, 0, 0), robot_xy=(0, 0), max_range=6.0, **K) is None


def test_close_click_never_goes_behind_the_robot():
    x, y, _ = click_to_map_goal(50, 50, 0.4, cam_rot=ROT, cam_t=(0, 0, 0), robot_xy=(0, 0), standoff=0.5, **K)
    assert x >= 0.0


def test_patch_depth_ignores_invalid_and_bounds():
    d = np.full((10, 10), np.nan, dtype=np.float32)
    d[5, 5] = 2.0
    d[5, 6] = 4.0
    assert patch_depth(d, 5, 5) == 3.0
    assert patch_depth(np.zeros((10, 10)), 5, 5) is None
    assert patch_depth(d, 50, 5) is None


def test_quat_identity_and_yaw90():
    assert np.allclose(quat_to_rot(0, 0, 0, 1), np.eye(3))
    s = math.sqrt(0.5)
    assert np.allclose(quat_to_rot(0, 0, s, s) @ [1, 0, 0], [0, 1, 0])
