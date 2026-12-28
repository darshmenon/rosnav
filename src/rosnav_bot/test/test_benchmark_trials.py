"""Seeds, goal timeout defaults and invalid-on-crash helpers in benchmark.py (no ROS graph)."""
import importlib
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
bm = importlib.import_module('benchmark')


def _goals(tmp_path, text):
    p = tmp_path / 'g.yaml'
    p.write_text(text)
    return str(p)


def test_default_seeds_are_goal_index(tmp_path):
    p = _goals(tmp_path, 'waypoints:\n  - [1, 0, 0]\n  - [2, 0, 0]\n')
    assert bm._load_goal_seeds(p, 2) == [0, 1]
    assert bm._load_goal_seeds('', 4) == [0, 1, 2, 3]


def test_seeds_list_used(tmp_path):
    p = _goals(tmp_path, 'waypoints:\n  - [1, 0, 0]\n  - [2, 0, 0]\nseeds: [41, 42]\n')
    assert bm._load_goal_seeds(p, 2) == [41, 42]


@pytest.mark.parametrize('seeds', ['[1]', '[1, 1]', '[1, 2.5]', '[1, true]', '7'])
def test_bad_seeds_refused(tmp_path, seeds):
    p = _goals(tmp_path, 'waypoints:\n  - [1, 0, 0]\n  - [2, 0, 0]\nseeds: %s\n' % seeds)
    with pytest.raises(ValueError):
        bm._load_goal_seeds(p, 2)


def test_invalid_run_is_excluded_and_carries_seed():
    r = bm._invalid_run(3, 99, (1.0, 2.0, 90.0), 'nav2 down')
    assert r['invalid'] and r['success'] is False and r['seed'] == 99
    assert r['goal'] == {'x': 1.0, 'y': 2.0, 'yaw_deg': 90.0}
    assert r['invalid_reason'] == 'nav2 down'
