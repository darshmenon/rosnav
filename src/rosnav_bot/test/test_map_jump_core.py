import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from map_jump_core import JumpDetector  # noqa: E402


def test_slow_drift_is_not_a_jump():
    d = JumpDetector()
    assert all(d.update(i * 0.1, i * 0.01, 0.0, i * 0.002) is None for i in range(100))


def test_run_h_and_run_s_jumps_are_caught_once_each():
    d = JumpDetector()
    d.update(0.0, 0.0, 0.0, 0.0)
    assert d.update(1.0, 0.0, 0.0, 0.0) is None
    e = d.update(2.0, 0.01, -4.11, 0.0)                      # run S: 4.1 m in y
    assert e and abs(e['trans_m'] - 4.11) < 0.01 and e['count'] == 1
    assert d.update(3.0, 0.06, -3.94, 0.03) is None          # settling afterwards is not a second jump
    e2 = d.update(4.0, -4.2, -8.2, math.pi)                  # run H: big move and ~180 deg turn
    assert e2 and e2['count'] == 2 and e2['rot_deg'] > 170


def test_rotation_only_jump_and_recent_window():
    d = JumpDetector(rot_deg=10.0)
    d.update(0.0, 0.0, 0.0, 0.0)
    assert d.update(1.0, 0.0, 0.0, math.radians(25)) is not None
    assert d.recent(3.0) and not d.recent(10.0)


def test_angle_wraps_across_pi():
    d = JumpDetector()
    d.update(0.0, 0.0, 0.0, math.radians(179))
    assert d.update(1.0, 0.0, 0.0, math.radians(-179)) is None    # 2 deg apart, not 358


def test_jump_is_measured_at_the_robot_not_the_odom_origin():
    d = JumpDetector(trans_m=0.3, rot_deg=10.0)
    d.update(0.0, 0.0, 0.0, 0.0, ref=(20.0, 0.0))
    e = d.update(1.0, 0.0, 0.0, math.radians(2.0), ref=(20.0, 0.0))   # 2 deg correction, robot 20 m out
    assert e is not None and abs(e['trans_m'] - 0.70) < 0.01
    d2 = JumpDetector(trans_m=0.3, rot_deg=10.0)
    d2.update(0.0, 0.0, 0.0, 0.0, ref=(0.0, 0.0))
    assert d2.update(1.0, 0.0, 0.0, math.radians(2.0), ref=(0.0, 0.0)) is None   # same correction at the origin: nothing
