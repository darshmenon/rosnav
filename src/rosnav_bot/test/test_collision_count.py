"""collision_count: events from contact messages, no ROS."""
import importlib.util
import os
from types import SimpleNamespace as NS

_S = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'collision_count.py')
_spec = importlib.util.spec_from_file_location('collision_count', _S)
cc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cc)


def msg(*pairs):
    return NS(contacts=[NS(collision1=NS(name=a), collision2=NS(name=b)) for a, b in pairs])


WALL = ('bot::base_link::collision', 'cafe::wall_3::collision')
FLOOR = ('bot::wheel_l::collision', 'ground_plane::link::collision')


def test_ground_contact_never_counts():
    c = cc.CollisionCounter()
    for t in range(5):
        c.feed(float(t), msg(FLOOR))
    assert c.events == 0


def test_continuous_contact_is_one_event_and_gap_starts_a_new_one():
    c = cc.CollisionCounter(gap_s=1.0)
    assert c.feed(0.0, msg(WALL, FLOOR)) is True
    assert c.feed(0.2, msg(WALL)) is False
    assert c.feed(0.9, msg(WALL)) is False      # still the same touch
    assert c.feed(2.5, msg(WALL)) is True       # 1.6 s of nothing, then a new one
    assert c.events == 2


def test_empty_and_robot_filter():
    c = cc.CollisionCounter(robot='bot')
    c.feed(0.0, msg())
    c.feed(1.0, msg(('crate::a', 'cafe::wall_3::collision')))   # two world objects
    assert c.events == 0
    c.feed(2.0, msg(WALL))
    assert c.events == 1
