"""cbf_safety_filter.cbf_filter: pure maths, no ROS node (rclpy is imported lazily in main)."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import cbf_safety_filter as cbf  # noqa: E402

ORIGIN = (0.0, 0.0, 0.0)          # facing +x


def test_no_neighbours_passes_command_through():
    assert cbf.cbf_filter((0.3, 0.2), ORIGIN, []) == (0.3, 0.2, 0)


def test_far_neighbour_does_not_change_command():
    v, w, bad = cbf.cbf_filter((0.3, 0.0), ORIGIN, [(10.0, 0.0, 0.0, 0.0)])
    assert (v, w, bad) == (0.3, 0.0, 0)


def test_neighbour_ahead_slows_the_robot():
    # Tracked point sits at x=0.25, neighbour at 1.0: gap 0.75 < safe_dist 0.8, so h < 0.
    v, w, bad = cbf.cbf_filter((0.4, 0.0), ORIGIN, [(1.0, 0.0, 0.0, 0.0)])
    assert v < 0.4 and bad == 0


def test_result_satisfies_the_barrier_constraint():
    nb = [(1.0, 0.1, 0.0, 0.0)]
    v, w, bad = cbf.cbf_filter((0.4, 0.0), ORIGIN, nb)
    look, alpha, d = 0.25, 1.0, 0.8
    rx, ry = look - 1.0, 0.0 - 0.1
    h = rx * rx + ry * ry - d * d
    a1 = 2 * rx
    a2 = 2 * look * ry
    assert a1 * v + a2 * w - (-alpha * h) >= -1e-6
    assert bad == 0


def test_neighbour_behind_leaves_forward_motion_alone():
    v, w, bad = cbf.cbf_filter((0.3, 0.0), ORIGIN, [(-2.0, 0.0, 0.0, 0.0)])
    assert (v, w, bad) == (0.3, 0.0, 0)


def test_speed_limits_are_applied():
    v, w, _ = cbf.cbf_filter((2.0, -9.0), ORIGIN, [], max_v=0.5, max_w=1.5)
    assert (v, w) == (0.5, -1.5)


def test_approaching_neighbour_forces_a_stronger_slowdown():
    still = cbf.cbf_filter((0.4, 0.0), ORIGIN, [(1.2, 0.0, 0.0, 0.0)])[0]
    coming = cbf.cbf_filter((0.4, 0.0), ORIGIN, [(1.2, 0.0, -0.3, 0.0)])[0]
    assert coming <= still


def test_pose_yaw_is_respected():
    # Robot faces +y; neighbour is on +y, so forward motion is blocked just the same.
    v, _, _ = cbf.cbf_filter((0.4, 0.0), (0.0, 0.0, math.pi / 2), [(0.0, 1.0, 0.0, 0.0)])
    assert v < 0.4


def test_infeasible_with_tight_limits_is_flagged():
    # Neighbour is almost on top of the tracked point and speed limits are tiny.
    _, _, bad = cbf.cbf_filter((0.0, 0.0), ORIGIN, [(0.25, 0.0, -5.0, 0.0)], max_v=0.01, max_w=0.01)
    assert bad == 1
