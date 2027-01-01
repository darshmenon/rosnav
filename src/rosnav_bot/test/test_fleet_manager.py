"""Pure helpers in fleet_manager: location lookup and yaw/angle maths."""
import math
import os
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs')
import fleet_manager as fm  # noqa: E402


def quat(yaw):
    x, y, z, w = fm._yaw_to_quat(yaw)
    return SimpleNamespace(x=x, y=y, z=z, w=w)


def test_resolve_location_converts_degrees_to_radians():
    x, y, yaw = fm._resolve_location('dock', {'dock': [1.5, -2.0, 90]})
    assert (x, y) == (1.5, -2.0)
    assert yaw == pytest.approx(math.pi / 2)


def test_resolve_location_defaults_yaw_to_zero():
    assert fm._resolve_location('a', {'a': [3, 4]}) == (3.0, 4.0, 0.0)


def test_resolve_location_unknown_lists_known_names():
    with pytest.raises(KeyError) as err:
        fm._resolve_location('nope', {'a': [0, 0], 'b': [1, 1]})
    msg = str(err.value)
    assert 'nope' in msg and "'a'" in msg and "'b'" in msg


def test_yaw_to_quat_is_unit_and_planar():
    x, y, z, w = fm._yaw_to_quat(1.2)
    assert (x, y) == (0.0, 0.0)
    assert z * z + w * w == pytest.approx(1.0)


@pytest.mark.parametrize('yaw', [0.0, 0.5, -1.0, math.pi / 2, -math.pi / 2, 3.0])
def test_yaw_quat_round_trip(yaw):
    assert fm._yaw_from_quat(quat(yaw)) == pytest.approx(yaw)


def test_angle_diff_simple():
    assert fm._angle_diff(0.5, 0.2) == pytest.approx(0.3)
    assert fm._angle_diff(0.2, 0.5) == pytest.approx(-0.3)


def test_angle_diff_takes_shortest_way_across_pi():
    # 170 deg to -170 deg is 20 deg the short way, not 340.
    a, b = math.radians(-170), math.radians(170)
    assert fm._angle_diff(a, b) == pytest.approx(math.radians(20))
    assert fm._angle_diff(b, a) == pytest.approx(math.radians(-20))


def test_angle_diff_wraps_full_turns():
    assert fm._angle_diff(2 * math.pi + 0.1, 0.0) == pytest.approx(0.1)


def test_load_locations_without_yaml_is_empty(monkeypatch):
    monkeypatch.setattr(fm, 'HAS_YAML', False)
    assert fm._load_locations() == {}
    assert fm._load_dock_cfg() == {}


def test_station_name_empty_namespace_has_no_double_slash():
    # `fleet_manager.py dock '' charging_dock` (README section 11) passes an empty namespace.
    f = fm.FleetNode._station_name
    assert f(None, '', 'dock_to_station') == '/dock_to_station'
    assert f(None, 'robot1', 'dock_to_station') == '/robot1/dock_to_station'
