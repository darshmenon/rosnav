"""visual_health launch option: declared default-off, wires both nodes (static, no ROS needed)."""
import ast
import os

LAUNCH = os.path.join(os.path.dirname(__file__), '..', 'launch', 'slam_nav.launch.py')


def _tree():
    return ast.parse(open(LAUNCH).read())


def test_visual_health_arg_declared_default_false():
    found = None
    for n in ast.walk(_tree()):
        if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == 'DeclareLaunchArgument':
            kw = {k.arg: k.value for k in n.keywords}
            if isinstance(kw.get('name'), ast.Constant) and kw['name'].value == 'visual_health':
                found = kw
    assert found is not None
    assert found['default_value'].value == 'false'


def test_visual_health_executables_referenced():
    strings = {n.value for n in ast.walk(_tree()) if isinstance(n, ast.Constant) and isinstance(n.value, str)}
    assert 'tracking_lost_monitor.py' in strings
    assert 'visual_health_map.py' in strings


def test_visual_health_forces_camera_and_in_actions():
    text = open(LAUNCH).read()
    assert "LaunchConfiguration('visual_health')" in text
    assert '*visual_health,' in text
