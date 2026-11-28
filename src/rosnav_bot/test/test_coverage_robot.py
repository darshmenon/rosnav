"""coverage_planner: waypoints the footprint can turn on, and pose/map lookup for a namespaced robot."""
import ast
import glob
import importlib.util
import math
import os
import re
from types import SimpleNamespace as NS

import pytest

_PKG = os.path.join(os.path.dirname(__file__), '..')
# No module-level skip: it aborts collection of the whole session under ROS's launch_testing pytest hook.
try:
    _spec = importlib.util.spec_from_file_location('coverage_planner', os.path.join(_PKG, 'scripts', 'coverage_planner.py'))
    cp = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(cp)
    import tf2_ros
    from geometry_msgs.msg import TransformStamped
except ImportError:
    cp = None

pytestmark = pytest.mark.skipif(cp is None, reason='ROS Nav2 messages not installed')


def _footprint_reach():
    """Farthest footprint corner from base_link over every Nav2 params file that declares a polygon."""
    reach = []
    for path in glob.glob(os.path.join(_PKG, 'config', 'nav2*.yaml')):
        with open(path) as f:
            for text in re.findall(r'^\s*footprint:\s*"(\[\[.*?\]\])"', f.read(), re.M):
                reach += [math.hypot(x, y) for x, y in ast.literal_eval(text)]
    assert reach
    return max(reach)


def test_default_clearance_lets_the_footprint_turn():
    assert cp.ROBOT_RADIUS >= _footprint_reach()
    with open(os.path.join(_PKG, 'scripts', 'multi_coverage.py')) as f:
        multi = float(re.search(r"declare_parameter\('robot_radius',\s*([0-9.]+)\)", f.read()).group(1))
    assert multi >= _footprint_reach()


def test_waypoints_keep_the_footprint_off_the_walls():
    res, size = 0.05, 100                       # 5 m room with a one-cell wall all round
    data = [100 if r in (0, size - 1) or c in (0, size - 1) else 0 for r in range(size) for c in range(size)]
    origin = NS(position=NS(x=0.0, y=0.0))
    stub = NS(_map=NS(info=NS(resolution=res, width=size, height=size, origin=origin), data=data),
              _radius=cp.ROBOT_RADIUS, _spacing=0.5, _from_bot=False, _rx_min=-1e9, _rx_max=1e9,
              _ry_min=-1e9, _ry_max=1e9, _get_robot_pose=lambda: (None, None))
    waypoints = cp.CoveragePlanner._compute_coverage(stub)
    assert waypoints
    nearest_wall = min(min(x, y, size * res - x, size * res - y) - res for x, y, _ in waypoints)
    assert nearest_wall >= _footprint_reach()


def test_map_topics():
    assert cp.map_topics('') == ['/map']
    assert cp.map_topics('robot1') == ['/robot1/map', '/map']
    assert cp.map_topics('robot1', '/map_merged') == ['/map_merged']


def _buffer(parent, child, x):
    buf = tf2_ros.Buffer()
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x = x
    buf.set_transform_static(t, 'test')
    return buf


def _pose(shared, own=None, ns='robot1', frame='map'):
    stub = NS(_tf_buf=shared, _ns_tf_buf=own, _ns=ns, _map=NS(header=NS(frame_id=frame)))
    return cp.CoveragePlanner._get_robot_pose(stub)


def test_pose_from_prefixed_frame_on_shared_tf():
    assert _pose(_buffer('map', 'robot1/base_link', 1.0), tf2_ros.Buffer()) == (1.0, 0.0)


def test_pose_from_the_robots_own_tf_topic():
    assert _pose(tf2_ros.Buffer(), _buffer('map', 'base_link', 2.0)) == (2.0, 0.0)


def test_own_tf_topic_wins_over_unprefixed_shared_frame():
    assert _pose(_buffer('map', 'base_link', 9.0), _buffer('map', 'base_link', 2.0)) == (2.0, 0.0)


def test_another_robots_frame_is_not_used():
    assert _pose(_buffer('map', 'robot2/base_link', 1.0), tf2_ros.Buffer()) == (None, None)


def test_pose_is_looked_up_in_the_map_messages_frame():
    shared = _buffer('robot1/map', 'robot1/base_link', 3.0)
    assert _pose(shared, tf2_ros.Buffer(), frame='robot1/map') == (3.0, 0.0)


def test_without_namespace_uses_base_link():
    assert _pose(_buffer('map', 'base_link', 4.0), ns='', frame='') == (4.0, 0.0)
