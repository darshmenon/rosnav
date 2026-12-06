"""viewpoint_planner: what a goal would newly see, set cover over candidates, visit order."""
import importlib.util
import os

import numpy as np

_SCRIPT = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'viewpoint_planner.py')
_spec = importlib.util.spec_from_file_location('viewpoint_planner', _SCRIPT)
vp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(vp)


def test_wall_blocks_the_view():
    grid = np.full((21, 41), -1, dtype=np.int16)
    grid[:, :21] = 0
    open_view = len(vp.visible_unknown(grid, (10, 10), 30))
    grid[:, 21] = 100
    assert open_view > 0
    assert len(vp.visible_unknown(grid, (10, 10), 30)) == 0


def test_cover_skips_a_view_that_adds_nothing():
    views = [np.arange(0, 100), np.arange(0, 100), np.arange(100, 130)]
    chosen, new = vp.greedy_cover(views, [1.0, 2.0, 5.0])
    assert chosen == [0, 2] and new == [100, 30]


def test_order_prefers_revealing_much_area_soon():
    first = vp.best_first([0, 1], [10, 1000], [1.0, 2.0], [(1.0, 0.0), (-2.0, 0.0)])
    assert first == 1
    assert vp.best_first([], [], [], []) is None
