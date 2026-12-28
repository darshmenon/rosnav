"""scan_quality_gate: +inf is free space when inf_is_free (depth-camera scans), NaN is always unknown."""
import math
import os
import sys

import pytest

rclpy = pytest.importorskip('rclpy')
import rclpy.node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import scan_quality_gate as g  # noqa: E402


@pytest.fixture(scope='module', autouse=True)
def _ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def _scan(ranges):
    m = LaserScan()
    m.header.frame_id = 'base_link'
    m.header.stamp.sec = 10
    m.angle_min, m.angle_max = -0.8, 0.8
    m.angle_increment = 1.6 / (len(ranges) - 1)
    m.range_min, m.range_max = 0.25, 6.0
    m.ranges = list(ranges)
    return m


def _build(**over):
    """The real node, constructed with parameter overrides (never spun)."""
    orig = rclpy.node.Node.__init__

    def patched(self, name, **kw):
        kw['parameter_overrides'] = [Parameter(k, value=v) for k, v in over.items()]
        orig(self, name, **kw)

    rclpy.node.Node.__init__ = patched
    try:
        return g.ScanQualityGate()
    finally:
        rclpy.node.Node.__init__ = orig


def test_clear_view_rejected_by_default():
    node = _build()
    assert node._classify(_scan([math.inf] * 160)) is not None
    node.destroy_node()


def test_clear_view_accepted_with_inf_is_free():
    node = _build(inf_is_free=True)
    assert node._classify(_scan([math.inf] * 160)) is None
    node.destroy_node()


def test_blind_nan_scan_still_rejected_with_inf_is_free():
    node = _build(inf_is_free=True)
    assert node._classify(_scan([math.nan] * 160)) == 'too_many_nan'
    node.destroy_node()


def test_obstacles_plus_inf_accepted_with_inf_is_free():
    node = _build(inf_is_free=True)
    assert node._classify(_scan([math.inf] * 120 + [2.0] * 40)) is None
    node.destroy_node()
