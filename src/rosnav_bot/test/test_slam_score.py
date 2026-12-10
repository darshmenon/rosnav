import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import slam_score as ss  # noqa: E402


def _wall():
    return np.stack([np.linspace(0, 5, 101), np.zeros(101)], 1)


def test_exact_walls_all_within_10cm():
    m = ss.wall_metrics(_wall(), _wall())
    assert m['within10_pct'] == 100.0 and m['ghost_05'] == 0


def test_ghost_cells_counted():
    s = np.vstack([_wall(), [[2.0, 0.7], [2.0, 1.5], [3.0, 0.2]]])
    m = ss.wall_metrics(s, _wall())
    assert m['ghost_05'] == 2 and m['ghost_1'] == 1 and m['n'] == 104


def test_shifted_walls_fail_10cm():
    m = ss.wall_metrics(_wall() + [0.0, 0.3], _wall())
    assert m['within10_pct'] == 0.0 and abs(m['median_cm'] - 30.0) < 1.0


def test_path_length_and_gap():
    assert abs(ss.path_length([[0, 0], [3, 4], [3, 10]]) - 11.0) < 1e-9
    assert ss.path_length([[0, 0]]) == 0.0
    assert ss.max_gap([0.0, 0.5, 3.5, 4.0]) == 3.0
