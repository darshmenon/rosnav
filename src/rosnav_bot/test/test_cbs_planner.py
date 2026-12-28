"""Pure CBS planning core + mapf:= launch arg (no ROS nodes, no sim)."""
import importlib.util
import os

import numpy as np
import pytest

_D = os.path.join(os.path.dirname(__file__), '..')


def _load(name, rel):
    s = importlib.util.spec_from_file_location(name, os.path.join(_D, rel))
    m = importlib.util.module_from_spec(s)
    s.loader.exec_module(m)
    return m


cbs = _load('cbs_planner_mod', 'scripts/cbs_planner.py')
ml = _load('multi_robot_launch_mapf', 'launch/multi_robot.launch.py')


def _no_conflict(paths):
    return cbs._first_conflict(paths) is None


def _valid_steps(paths, free):
    for p in paths.values():
        for a, b in zip(p, p[1:]):
            assert abs(a[0] - b[0]) + abs(a[1] - b[1]) <= 1
            assert free[b[0]][b[1]]


def test_single_agent_shortest():
    free = np.ones((3, 5), bool)
    r = cbs.plan_paths(free, {'a': {'start': (1, 0), 'goal': (1, 4)}})
    assert r['ok'] and r['paths']['a'][0] == (1, 0) and r['paths']['a'][-1] == (1, 4)
    assert r['makespan'] == 4 and r['sum_of_costs'] == 4


def test_swap_in_corridor_resolved_with_pocket():
    # corridor row 1 with a side pocket at (0,2) so a swap is possible
    free = np.zeros((2, 5), bool)
    free[1, :] = True
    free[0, 2] = True
    ag = {'a': {'start': (1, 0), 'goal': (1, 4)}, 'b': {'start': (1, 4), 'goal': (1, 0)}}
    r = cbs.plan_paths(free, ag)
    assert r['ok'], r['reason']
    assert _no_conflict(r['paths']) and _valid_steps(r['paths'], free) is None
    assert r['sum_of_costs'] > 8 and r['makespan'] >= 4


def test_vertex_conflict_detected_and_resolved():
    assert cbs._first_conflict({'a': [(0, 0), (0, 1)], 'b': [(0, 2), (0, 1)]})[0] == 'vertex'
    free = np.ones((3, 3), bool)
    ag = {'a': {'start': (1, 0), 'goal': (1, 2)}, 'b': {'start': (0, 1), 'goal': (2, 1)}}
    r = cbs.plan_paths(free, ag)
    assert r['ok'] and _no_conflict(r['paths'])


def test_edge_conflict_detected():
    c = cbs._first_conflict({'a': [(0, 0), (0, 1)], 'b': [(0, 1), (0, 0)]})
    assert c[0] == 'edge'
    free = np.ones((1, 3), bool)  # 1-wide: swap impossible
    r = cbs.plan_paths(free, {'a': {'start': (0, 0), 'goal': (0, 1)},
                              'b': {'start': (0, 1), 'goal': (0, 0)}}, max_horizon=12, max_nodes=50)
    assert not r['ok'] and r['paths'] is None and r['reason']


def test_unsolvable_blocked_goal_and_unreachable():
    free = np.ones((3, 3), bool)
    free[1, 1] = False
    r = cbs.plan_paths(free, {'a': {'start': (0, 0), 'goal': (1, 1)}})
    assert not r['ok'] and 'blocked' in r['reason']
    wall = np.ones((3, 3), bool)
    wall[:, 1] = False
    r = cbs.plan_paths(wall, {'a': {'start': (0, 0), 'goal': (0, 2)}}, max_horizon=20)
    assert not r['ok'] and 'no path' in r['reason']


def test_shared_goal_and_empty_rejected():
    free = np.ones((3, 3), bool)
    r = cbs.plan_paths(free, {'a': {'start': (0, 0), 'goal': (2, 2)}, 'b': {'start': (0, 2), 'goal': (2, 2)}})
    assert not r['ok'] and 'share goal' in r['reason']
    assert cbs.plan_paths(free, {})['reason'] == 'no agents'


def test_node_budget_returns_clear_failure():
    free = np.ones((1, 3), bool)
    r = cbs.plan_paths(free, {'a': {'start': (0, 0), 'goal': (0, 2)},
                              'b': {'start': (0, 2), 'goal': (0, 0)}}, max_horizon=30, max_nodes=1)
    assert not r['ok'] and r['paths'] is None and r['nodes'] >= 1 and 'budget' in r['reason']


def test_deterministic():
    free = np.ones((5, 5), bool)
    ag = {'a': {'start': (0, 0), 'goal': (4, 4)}, 'b': {'start': (4, 4), 'goal': (0, 0)},
          'c': {'start': (0, 4), 'goal': (4, 0)}}
    r1, r2 = cbs.plan_paths(free, ag), cbs.plan_paths(free, ag)
    assert r1['ok'] and r1['paths'] == r2['paths'] and r1['nodes'] == r2['nodes']
    assert _no_conflict(r1['paths'])


def test_path_metrics():
    m = cbs.path_metrics({'a': [(0, 0), (0, 1)], 'b': [(0, 0), (0, 1), (0, 2), (0, 3)]})
    assert m == {'makespan': 3, 'sum_of_costs': 4}


# ── mapf:= launch arg ────────────────────────────────────────────────────────

def test_mapf_default_is_priority_and_cbs_accepted():
    assert ml._parse_mapf('') == 'priority' and ml._parse_mapf('priority') == 'priority'
    assert ml._parse_mapf(' CBS ') == 'cbs'


@pytest.mark.parametrize('bad', ['mutex', 'ecbs', 'foo'])
def test_mapf_unknown_rejected(bad):
    with pytest.raises(ValueError, match='mapf must be one of'):
        ml._parse_mapf(bad)


def test_mapf_arg_declared_with_default_priority(monkeypatch):
    monkeypatch.setattr(ml, 'get_package_share_directory', lambda _n: _D)
    d = {a.name: a for a in ml.generate_launch_description().entities
         if type(a).__name__ == 'DeclareLaunchArgument'}
    assert 'mapf' in d and 'mapf_goals_json' in d
    assert ''.join(t.text for t in d['mapf'].default_value) == 'priority'


def test_cbs_node_wiring():
    n = ml._cbs_planner_node('[]', ['robot1'])
    assert n.node_executable == 'cbs_planner.py'


def test_elapsed_s():
    r = cbs.plan_paths(np.ones((3, 3), bool), {'a': {'start': (0, 0), 'goal': (2, 2)}})
    assert r['ok'] and r['elapsed_s'] >= 0.0
    assert 'elapsed_s' in cbs.plan_paths(np.ones((3, 3), bool), {})


def test_load_goals(tmp_path):
    y = tmp_path / 'g.yaml'
    y.write_text('robot1: {start: [0, 0], goal: [2.0, 1.0]}\nrobot2: {goal: [-1, 3]}\n')
    g = cbs.load_goals(str(y))
    assert g[0] == {'ns': 'robot1', 'goal_x': 2.0, 'goal_y': 1.0, 'start_x': 0.0, 'start_y': 0.0}
    assert g[1] == {'ns': 'robot2', 'goal_x': -1.0, 'goal_y': 3.0}
    j = tmp_path / 'g.json'
    j.write_text('[{"ns": "robot1", "goal_x": 2.0, "goal_y": 1.0}]')
    assert cbs.load_goals(str(j))[0]['ns'] == 'robot1'


def test_load_goals_errors(tmp_path):
    with pytest.raises(FileNotFoundError):
        cbs.load_goals(str(tmp_path / 'nope.yaml'))
    for body in ('robot1: {goal: [1]}', 'robot1: {start: [0, 0]}', '[1, 2]', '{}', 'a: [unclosed'):
        f = tmp_path / 'bad.yaml'
        f.write_text(body)
        with pytest.raises(ValueError):
            cbs.load_goals(str(f))
