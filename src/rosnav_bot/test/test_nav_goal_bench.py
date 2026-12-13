import importlib.util
import os
import random

from nav_msgs.msg import OccupancyGrid

_p = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'nav_goal_bench.py')
_s = importlib.util.spec_from_file_location('ngb', _p)
ngb = importlib.util.module_from_spec(_s)
_s.loader.exec_module(ngb)


def _grid(w=100, h=100, wall=False):
    g = OccupancyGrid()
    g.info.width, g.info.height, g.info.resolution = w, h, 0.1
    g.info.origin.position.x = g.info.origin.position.y = -5.0
    d = [0] * (w * h)
    if wall:
        d = [100] * (w * h)
    g.data = d
    return g


def test_goal_is_clear_and_in_range():
    rng = random.Random(1)
    for _ in range(20):
        x, y = ngb.pick_goal(_grid(), rng, 0.0, 0.0, 2.0, 3.5, 0.5)
        assert 1.9 <= (x * x + y * y) ** 0.5 <= 3.6


def test_no_goal_in_a_solid_map():
    assert ngb.pick_goal(_grid(wall=True), random.Random(1), 0, 0, 1, 3, 0.3, tries=50) is None


def test_unknown_specks_do_not_block_a_goal():
    g = _grid()
    for k in range(0, len(g.data), 17):
        g.data[k] = -1  # sparse unknown cells like a live SLAM map
    assert ngb.pick_goal(g, random.Random(2), 0.0, 0.0, 2.0, 3.5, 0.5) is not None
