"""carrot_point() of scripts/pid_controller.py, plus the default-off guarantee of the node's new params."""
import importlib.util
import math
import os

import pytest

pytest.importorskip('rclpy')
_p = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'pid_controller.py')
_s = importlib.util.spec_from_file_location('pid_controller_mod', _p)
pc = importlib.util.module_from_spec(_s)
_s.loader.exec_module(pc)

PATH = [(float(i) * 0.1, 0.0) for i in range(41)]   # straight, 4 m


def test_point_is_carrot_metres_ahead_of_nearest_vertex():
    x, y = pc.carrot_point(PATH, (1.0, 0.2), 0.5)
    assert abs(x - 1.5) < 1e-9 and abs(y) < 1e-9


def test_clamps_to_last_vertex_and_handles_empty():
    assert pc.carrot_point(PATH, (3.9, 0.0), 0.5) == (4.0, 0.0)
    assert pc.carrot_point([], (0, 0), 0.5) is None


def test_follows_a_corner():
    path = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]
    x, y = pc.carrot_point(path, (0.0, 0.0), 1.5)
    assert abs(x - 1.0) < 1e-9 and abs(y - 0.5) < 1e-9


def test_node_defaults_leave_carrot_off():
    src = open(_p).read()
    assert "declare_parameter('carrot',         0.0)" in src and "declare_parameter('plan_topic',     '')" in src


def test_plan_in_another_frame_is_not_used():
    assert pc.plan_usable('odom', 'odom')
    assert pc.plan_usable('', 'odom') and pc.plan_usable('map', '')       # unknown -> accept
    assert not pc.plan_usable('map', 'odom')                              # Nav2's /plan is in map
