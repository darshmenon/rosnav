#!/usr/bin/env python3
"""Unit tests for the pure-logic pieces of scripts/frontier_explorer.py.

Loaded by `colcon test`. FrontierExplorer.__init__() blocks on
wait_for_server() and needs a running ROS graph, so these tests never
construct a real node — they build a bare instance via __new__() and set
only the attributes each method under test actually reads. That keeps the
grid math, polygon test, scoring and session-checkpoint logic reproducible
and checkable without Gazebo/Nav2 running.
"""
from types import SimpleNamespace
import importlib.util
import json
import math
import os

import numpy as np
import pytest

_SCRIPT = os.path.join(
    os.path.dirname(__file__), '..', 'scripts', 'frontier_explorer.py')
_spec = importlib.util.spec_from_file_location('frontier_explorer', _SCRIPT)
frontier_explorer = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(frontier_explorer)
FrontierExplorer = frontier_explorer.FrontierExplorer


class _FakeLogger:
    def info(self, *a, **k):
        pass

    def warn(self, *a, **k):
        pass

    def error(self, *a, **k):
        pass


def make_bare(**attrs):
    """A FrontierExplorer instance with __init__ skipped (no rclpy/Nav2
    needed) and only the given attributes set, for testing one method."""
    obj = FrontierExplorer.__new__(FrontierExplorer)
    obj.get_logger = _FakeLogger
    for k, v in attrs.items():
        setattr(obj, k, v)
    return obj


# ----------------------------------------------------------------------
# Exploration boundary (polygon parse + point-in-polygon)
# ----------------------------------------------------------------------
def test_parse_boundary_valid_square():
    pts = FrontierExplorer._parse_boundary([0.0, 0.0, 4.0, 0.0, 4.0, 4.0, 0.0, 4.0])
    assert pts == [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]


def test_parse_boundary_odd_length_drops_trailing_value():
    pts = FrontierExplorer._parse_boundary([0.0, 0.0, 4.0, 0.0, 4.0, 4.0, 0.0, 4.0, 9.0])
    assert pts == [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]


def test_parse_boundary_too_few_points_disables():
    assert FrontierExplorer._parse_boundary([0.0, 0.0, 1.0, 1.0]) == []


def test_parse_boundary_empty_disables():
    assert FrontierExplorer._parse_boundary([]) == []


def test_in_boundary_unbounded_when_no_polygon():
    explorer = make_bare(_boundary=[])
    assert explorer._in_boundary(1000.0, -1000.0) is True


def test_in_boundary_square():
    square = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
    explorer = make_bare(_boundary=square)
    assert explorer._in_boundary(2.0, 2.0) is True
    assert explorer._in_boundary(5.0, 2.0) is False
    assert explorer._in_boundary(-1.0, 2.0) is False


# ----------------------------------------------------------------------
# Frontier grid geometry (static methods, no ROS needed)
# ----------------------------------------------------------------------
def test_frontier_mask_detects_only_free_cells_touching_unknown():
    free = np.ones((3, 3), dtype=bool)
    unknown = np.zeros((3, 3), dtype=bool)
    unknown[2, 2] = True
    mask = FrontierExplorer._frontier_mask(free, unknown)
    expected = np.zeros((3, 3), dtype=bool)
    expected[1, 2] = True
    expected[2, 1] = True
    np.testing.assert_array_equal(mask, expected)


def test_line_free_open_path():
    free = np.ones((5, 5), dtype=bool)
    assert FrontierExplorer._line_free(0, 0, 4, 4, free) is True


def test_line_free_blocked_by_obstacle():
    free = np.ones((5, 5), dtype=bool)
    free[2, 2] = False
    assert FrontierExplorer._line_free(0, 0, 4, 4, free) is False


def test_line_free_out_of_bounds_endpoint():
    free = np.ones((3, 3), dtype=bool)
    assert FrontierExplorer._line_free(0, 0, 10, 10, free) is False


def test_cell_clearance_finds_nearest_hit():
    mask = np.zeros((7, 7), dtype=bool)
    mask[3, 5] = True  # 2 cells to the right of (3, 3)
    dist = FrontierExplorer._cell_clearance(3, 3, mask, radius_cells=4, resolution=0.5)
    assert dist == pytest.approx(1.0)  # 2 cells * 0.5m


def test_cell_clearance_no_hit_returns_radius_plus_one():
    mask = np.zeros((5, 5), dtype=bool)
    dist = FrontierExplorer._cell_clearance(2, 2, mask, radius_cells=2, resolution=0.1)
    assert dist == pytest.approx(0.3)  # (2 + 1) * 0.1


# ----------------------------------------------------------------------
# FOV-cast information gain (info_gain_mode='fov')
# ----------------------------------------------------------------------
def _fov_explorer(**overrides):
    attrs = dict(
        _info_gain_fov=math.radians(60), _info_gain_max_depth=0.5,
        _info_gain_angular_res=math.radians(5))
    attrs.update(overrides)
    return make_bare(**attrs)


def test_info_gain_fov_counts_cell_ahead_in_cone():
    unknown = np.zeros((21, 21), dtype=bool)
    occupied = np.zeros((21, 21), dtype=bool)
    unknown[10, 12] = True  # 2 cells "ahead" (heading=0 -> +x/+col)
    explorer = _fov_explorer()
    gain = explorer._info_gain_fov_cast((10, 10), 0.0, unknown, occupied, resolution=0.1)
    assert gain == pytest.approx(0.01)  # exactly 1 cell * 0.1^2


def test_info_gain_fov_excludes_cell_behind_heading():
    unknown = np.zeros((21, 21), dtype=bool)
    occupied = np.zeros((21, 21), dtype=bool)
    unknown[10, 7] = True  # 3 cells "behind" heading=0 (a 60deg-wide forward cone misses it)
    explorer = _fov_explorer()
    gain = explorer._info_gain_fov_cast((10, 10), 0.0, unknown, occupied, resolution=0.1)
    assert gain == pytest.approx(0.0)


def test_info_gain_fov_stops_at_occlusion():
    unknown = np.zeros((21, 21), dtype=bool)
    occupied = np.zeros((21, 21), dtype=bool)
    occupied[10, 11] = True  # wall 1 cell ahead
    unknown[10, 13] = True   # unknown cell 3 cells ahead, behind the wall
    explorer = _fov_explorer(_info_gain_max_depth=0.5)
    gain = explorer._info_gain_fov_cast((10, 10), 0.0, unknown, occupied, resolution=0.1)
    assert gain == pytest.approx(0.0)  # occluded — never seen


def test_info_gain_fov_respects_heading_direction():
    unknown = np.zeros((21, 21), dtype=bool)
    occupied = np.zeros((21, 21), dtype=bool)
    unknown[10, 8] = True  # 2 cells to the left
    explorer = _fov_explorer()
    facing_left = explorer._info_gain_fov_cast(
        (10, 10), math.pi, unknown, occupied, resolution=0.1)
    facing_right = explorer._info_gain_fov_cast(
        (10, 10), 0.0, unknown, occupied, resolution=0.1)
    assert facing_left == pytest.approx(0.01)
    assert facing_right == pytest.approx(0.0)


# ----------------------------------------------------------------------
# Scoring
# ----------------------------------------------------------------------
def test_suspicious_frontier_ratio_scales_with_size_over_clearance():
    explorer = make_bare(_suspect_buffer=1.0)
    small = explorer._suspicious_frontier_ratio(size_m=1.0, clearance=1.0)
    large = explorer._suspicious_frontier_ratio(size_m=10.0, clearance=0.0)
    assert large > small


def test_score_frontier_utility_prefers_closer_larger_frontier():
    explorer = make_bare(
        _scorer='utility', _suspect_ratio=3.0, _suspect_penalty=8.0,
        _suspect_buffer=1.0, _gain_scale=1.0, _potential_scale=3.0,
        _current_goal=None, _hyst_r=2.0, _hyst_gain=1.5,
    )
    near = {'size_m': 2.0, 'info_gain': 0.0, 'point': (1.0, 0.0), 'clearance': 1.0}
    far = {'size_m': 2.0, 'info_gain': 0.0, 'point': (10.0, 0.0), 'clearance': 1.0}
    assert explorer._score_frontier(near, 1.0) > explorer._score_frontier(far, 10.0)


def test_score_frontier_hysteresis_bonus_near_current_goal():
    explorer = make_bare(
        _scorer='utility', _suspect_ratio=3.0, _suspect_penalty=8.0,
        _suspect_buffer=1.0, _gain_scale=1.0, _potential_scale=3.0,
        _current_goal=(5.0, 0.0), _hyst_r=2.0, _hyst_gain=1.5,
    )
    close_to_current = {'size_m': 2.0, 'info_gain': 0.0, 'point': (5.5, 0.0), 'clearance': 1.0}
    far_from_current = {'size_m': 2.0, 'info_gain': 0.0, 'point': (5.5, 0.0), 'clearance': 1.0}
    with_bonus = explorer._score_frontier(close_to_current, 5.0)
    explorer._current_goal = None
    without_bonus = explorer._score_frontier(far_from_current, 5.0)
    assert with_bonus == pytest.approx(without_bonus + 1.5)


# ----------------------------------------------------------------------
# Failure memory / local-minimum progress checks
# ----------------------------------------------------------------------
def test_recently_failed_blocks_points_inside_adaptive_radius():
    explorer = make_bare(
        _failed_frontiers=[],
        _failed_frontier_cooldown=120.0,
        _failed_frontier_min_radius=0.75,
        _failed_frontier_max_radius=3.0,
        _failed_frontier_radius_scale=0.35,
        _suspect_ratio=3.0,
    )
    meta = {'size_m': 4.0, 'suspicious_ratio': 3.0}
    explorer._remember_failed_frontier((1.0, 2.0), meta)

    assert explorer._recently_failed(1.7, 2.0) is True
    assert explorer._recently_failed(2.6, 2.0) is False


def test_navigation_progress_detects_translation():
    explorer = make_bare(
        _nav_progress_pose=(0.0, 0.0),
        _nav_progress_free_cells=100,
        _local_min_translation=0.20,
        _local_min_free_growth=20,
    )

    assert explorer._navigation_made_progress((0.25, 0.0), 100) is True
    assert explorer._navigation_made_progress((0.10, 0.0), 100) is False


def test_navigation_progress_detects_map_growth():
    explorer = make_bare(
        _nav_progress_pose=(0.0, 0.0),
        _nav_progress_free_cells=100,
        _local_min_translation=0.20,
        _local_min_free_growth=20,
    )

    assert explorer._navigation_made_progress((0.0, 0.0), 125) is True
    assert explorer._navigation_made_progress((0.0, 0.0), 119) is False


# ----------------------------------------------------------------------
# Session checkpoint (save / resume)
# ----------------------------------------------------------------------
def test_session_checkpoint_roundtrip(tmp_path):
    path = str(tmp_path / 'session.json')
    saver = make_bare(_session_path=path, _visited=[(1.0, 2.0), (3.0, 4.0)])
    saver._save_session_checkpoint()

    with open(path) as f:
        data = json.load(f)
    assert data == {'visited': [[1.0, 2.0], [3.0, 4.0]]}

    loader = make_bare(_session_path=path, _visited=[])
    loader._load_session()
    assert loader._visited == [(1.0, 2.0), (3.0, 4.0)]


def test_load_session_missing_file_leaves_visited_untouched():
    explorer = make_bare(_session_path='/nonexistent/path/session.json', _visited=[])
    explorer._load_session()
    assert explorer._visited == []


def test_save_session_checkpoint_noop_when_path_empty(tmp_path):
    explorer = make_bare(_session_path='', _visited=[(1.0, 1.0)])
    explorer._save_session_checkpoint()
    assert list(tmp_path.iterdir()) == []


# ----------------------------------------------------------------------
# Cold-start spin (no frontiers in the first view)
# ----------------------------------------------------------------------
class _FakeProc:
    def __init__(self, running):
        self._running = running

    def poll(self):
        return None if self._running else 0


def _spin_calls(monkeypatch):
    calls = []
    monkeypatch.setattr(frontier_explorer.subprocess, 'Popen',
                        lambda cmd, **k: calls.append(cmd) or _FakeProc(True))
    return calls


def test_cold_start_spin_sends_one_spin_goal(monkeypatch):
    calls = _spin_calls(monkeypatch)
    ex = make_bare(_last_cold_spin=-1e9, _cold_spin_proc=None)
    ex._cold_start_spin((0.0, 0.0))
    assert len(calls) == 1 and '/spin' in calls[0]


def test_cold_start_spin_is_throttled_and_skips_without_pose(monkeypatch):
    calls = _spin_calls(monkeypatch)
    ex = make_bare(_last_cold_spin=-1e9, _cold_spin_proc=None)
    ex._cold_start_spin(None)                 # no TF yet: nothing to spin from
    assert calls == []
    ex._cold_start_spin((0.0, 0.0))
    ex._cold_spin_proc = None
    ex._cold_start_spin((0.0, 0.0))           # inside the 60 s window
    assert len(calls) == 1


def test_cold_start_spin_waits_for_running_spin(monkeypatch):
    calls = _spin_calls(monkeypatch)
    ex = make_bare(_last_cold_spin=-1e9, _cold_spin_proc=_FakeProc(True))
    ex._cold_start_spin((0.0, 0.0))
    assert calls == []


# ---- cramped start: goals that need no motion -----------------------------------------------

class _Origin:
    class position:
        x = 0.0
        y = 0.0


class _Info:
    origin = _Origin


class _Map:
    info = _Info


def _pool(*cells):
    # (unk_clear, occ_clear, bfs_dist, y, x) at 0.05 m/cell, origin (0, 0)
    return [(0.5, 0.5, 1.0, y, x) for y, x in cells]


def test_prefer_goals_needing_motion_drops_cells_under_the_robot():
    obj = make_bare(_min_goal_dist=0.35, _map=_Map)
    obj._robot_position = lambda: (0.5, 0.5)
    near, far = (10, 10), (10, 30)                     # ~0.0 m and ~1.0 m from (0.5, 0.5)
    got = obj._prefer_goals_needing_motion(_pool(near, far), 0.05)
    assert [(c[3], c[4]) for c in got] == [far]


def test_prefer_goals_needing_motion_keeps_all_when_everything_is_close():
    obj = make_bare(_min_goal_dist=0.35, _map=_Map)
    obj._robot_position = lambda: (0.5, 0.5)
    pool = _pool((10, 10), (11, 10))
    assert obj._prefer_goals_needing_motion(pool, 0.05) == pool


def test_prefer_goals_needing_motion_noop_without_pose_or_when_disabled():
    pool = _pool((10, 10), (10, 30))
    no_pose = make_bare(_min_goal_dist=0.35, _map=_Map)
    no_pose._robot_position = lambda: None
    assert no_pose._prefer_goals_needing_motion(pool, 0.05) == pool
    off = make_bare(_min_goal_dist=0.0, _map=_Map)
    off._robot_position = lambda: (0.5, 0.5)
    assert off._prefer_goals_needing_motion(pool, 0.05) == pool


class _Future:
    def __init__(self, status):
        self._s = status

    def result(self):
        class R:
            pass
        r = R()
        r.status = self._s
        return r


def _result_obj(goal, start, pos, elapsed=0.2):
    obj = make_bare(
        _current_goal_handle=object(), _ignore_next_result=False, _current_goal=goal,
        _goal_start_pos=start, _goal_sent_time=time_now() - elapsed, _success_max_dist=1.0,
        _min_progress=0.5, _min_goal_dist=0.35, _spurious_streak=0, _hold_goals_until=0.0,
        _visited=[], _current_frontier_meta=None, _last_goal_done=0.0, _navigating=True)
    obj._robot_position = lambda: pos
    return obj


def time_now():
    import time
    return time.monotonic()


def test_success_on_goal_already_under_robot_counts_as_visited():
    succ = frontier_explorer.GoalStatus.STATUS_SUCCEEDED
    obj = _result_obj(goal=(-0.06, -0.13), start=(0.0, 0.0), pos=(0.0, 0.0))
    obj._result_cb(_Future(succ))
    assert obj._visited == [(-0.06, -0.13)]
    assert obj._spurious_streak == 0 and obj._hold_goals_until == 0.0


def test_instant_success_on_far_goal_is_still_spurious():
    succ = frontier_explorer.GoalStatus.STATUS_SUCCEEDED
    obj = _result_obj(goal=(3.0, 0.0), start=(0.0, 0.0), pos=(0.0, 0.0), elapsed=0.1)
    obj._result_cb(_Future(succ))
    assert obj._visited == []
    assert obj._spurious_streak == 1 and obj._hold_goals_until > 0.0


def test_map_jump_distance_and_wraparound_angle():
    mj = frontier_explorer.map_jump
    assert mj(None, (0, 0, 0)) == (0.0, 0.0) and mj((0, 0, 0), None) == (0.0, 0.0)
    d, a = mj((0.0, 0.0, 0.0), (3.0, 4.0, 90.0))
    assert abs(d - 5.0) < 1e-9 and abs(a - 90.0) < 1e-9
    assert abs(mj((0, 0, 179.0), (0, 0, -179.0))[1] - 2.0) < 1e-9          # wraps through 180


def test_map_frame_jumped_only_on_big_steps_and_updates_baseline():
    ex = make_bare(_map_jump_m=1.0, _map_jump_deg=20.0, _last_map_odom=None)
    poses = iter([(0, 0, 0), (0.2, 0, 3), (6.46, 0, 67.6), (6.5, 0, 68.0)])
    ex._map_odom_pose = lambda: next(poses)
    assert [ex._map_frame_jumped() for _ in range(4)] == [False, False, True, False]   # first poll sets baseline, small step ignored


def test_map_frame_jump_can_be_disabled():
    ex = make_bare(_map_jump_m=0.0, _map_jump_deg=0.0, _last_map_odom=None)
    ex._map_odom_pose = lambda: (99, 99, 99)
    assert ex._map_frame_jumped() is False


# ----------------------------------------------------------------------
# Cold start: all candidates filtered before the first goal != "complete"
# ----------------------------------------------------------------------
def _cold_explorer():
    pick = {'n_total': 1, 'n_visited': 0, 'n_costmap': 0, 'n_near': 0,
            'n_failed': 0, 'n_suspicious': 1, 'n_unreachable': 0}
    spins, finished = [], []
    e = make_bare(
        _save_proc=None, _navigating=False, _hold_goals_until=0.0, _map=object(),
        _iteration=0, _cold_wait_start=None, _last_status_log=0.0, _scorer='utility',
        _empty_streak=0, _max_empty_wait=3, _last_map_update=1.0, _last_goal_done=0.0,
        _suspect_hard_ratio=6.0, _suspect_relax_rounds=3)   # relax rounds exhausted: this fixture tests the give-up path
    e._map_frame_jumped = lambda: False
    e._robot_position = lambda: (0.0, 0.0)
    e._find_frontiers = lambda pos: [{'point': (1.0, 1.0)}]
    e._best_frontier = lambda fr, pos: (None, pick)
    e._cold_start_spin = lambda pos: spins.append(pos)
    e._finish_exploration = lambda: finished.append(True)
    return e, spins, finished


def test_cold_start_all_filtered_waits_instead_of_finishing():
    e, spins, finished = _cold_explorer()
    e._explore()
    assert finished == [] and len(spins) == 1


def test_cold_start_relaxes_suspicious_early():
    e, spins, finished = _cold_explorer()
    e._suspect_relax_rounds = 0
    e._explore()                       # first pass starts the wait window and spins
    e._cold_wait_start -= 10.0
    e._explore()                       # 10 s in: loosen the suspicious reject instead of spinning again
    assert e._suspect_hard_ratio == 12.0 and e._suspect_relax_rounds == 1
    assert finished == [] and len(spins) == 1


def test_cold_start_gives_up_after_wait_window():
    e, spins, finished = _cold_explorer()
    e._explore()
    e._cold_wait_start -= 100.0
    e._explore()
    assert finished == [True]


class _GoalHandle:
    def __init__(self, accepted):
        self.accepted = accepted

    def get_result_async(self):
        class _F:
            def add_done_callback(self, cb):
                pass
        return _F()


class _GoalFuture:
    def __init__(self, handle):
        self._h = handle

    def result(self):
        return self._h


def test_startup_rejection_is_not_counted_or_blacklisted():
    """Nav2's action server is up before bt_navigator activates: the first goal gets rejected.
    That must not burn an iteration or blacklist the frontier (it ended the run as 'complete')."""
    failures = []
    obj = make_bare(_iteration=1, _ever_accepted=False, _current_goal=(0.2, 1.0),
                    _current_frontier_meta={}, _navigating=True)
    obj._register_failure = lambda *a: failures.append(a)
    obj._goal_response_cb(_GoalFuture(_GoalHandle(False)))
    assert obj._iteration == 0 and not obj._navigating and failures == []


def test_rejection_after_first_accept_still_blacklists():
    failures = []
    obj = make_bare(_iteration=3, _ever_accepted=True, _current_goal=(0.2, 1.0),
                    _current_frontier_meta={}, _navigating=True)
    obj._register_failure = lambda *a: failures.append(a)
    obj._goal_response_cb(_GoalFuture(_GoalHandle(False)))
    assert obj._iteration == 3 and len(failures) == 1


def test_first_accept_sets_flag():
    obj = make_bare(_iteration=1, _ever_accepted=False, _current_goal=(0.2, 1.0), _navigating=True, _bt_xml='')
    obj._result_cb = lambda f: None
    obj._goal_response_cb(_GoalFuture(_GoalHandle(True)))
    assert obj._ever_accepted


def test_inside_turning_circle_skips_sideways_goals_for_cars():
    """Ackermann: a goal 1.4 m straight sideways of a car with 0.66 m turning radius is inside its circle."""
    obj = make_bare(_min_turn_r=0.66)
    obj._robot_yaw = lambda: 0.0                       # facing +x
    assert obj._inside_turning_circle((0.0, 0.0), 0.2, 1.08)      # sideways, inside the left circle
    assert not obj._inside_turning_circle((0.0, 0.0), 3.0, 0.0)   # straight ahead
    assert not obj._inside_turning_circle((0.0, 0.0), 1.0, 2.5)   # far to the left, reachable by an arc
    obj._robot_yaw = lambda: math.pi / 2               # facing +y: the same goal is now straight ahead
    assert not obj._inside_turning_circle((0.0, 0.0), 0.2, 1.08)
    assert not make_bare(_min_turn_r=0.0)._inside_turning_circle((0.0, 0.0), 0.2, 1.08)   # off by default


def _turn_node(yaw, r=0.66):
    obj = make_bare(_min_turn_r=r)
    obj._robot_yaw = lambda: yaw
    return obj


def test_turning_circle_sideways_goal_is_unreachable():
    # goal 0.5 m to the left of a robot facing +x: inside the left turning circle
    assert _turn_node(0.0)._inside_turning_circle((0.0, 0.0), 0.2, 0.5)


def test_turning_circle_ahead_and_far_side_goals_are_reachable():
    n = _turn_node(0.0)
    assert not n._inside_turning_circle((0.0, 0.0), 2.0, 0.0)     # straight ahead
    assert not n._inside_turning_circle((0.0, 0.0), 2.0, 1.0)     # ahead-left, outside the circle
    assert not n._inside_turning_circle((0.0, 0.0), 0.0, 2.0)     # far to the left


def test_turning_circle_follows_robot_yaw_and_is_off_by_default():
    # robot faces +y: a goal 0.5 m to its left (-x) is inside; the same world offset is fine when facing +x
    assert _turn_node(math.pi / 2)._inside_turning_circle((0.0, 0.0), -0.5, 0.2)
    assert not _turn_node(0.0, r=0.0)._inside_turning_circle((0.0, 0.0), 0.2, 0.5)
    assert not _turn_node(0.0)._inside_turning_circle(None, 0.2, 0.5)


def test_reachable_mask_matches_bfs_and_skips_islands():
    from types import SimpleNamespace
    from collections import deque
    free = np.zeros((40, 40), bool)
    free[2:20, 2:20] = True
    free[25:35, 25:35] = True           # island, unreachable from the first room
    free[10, 20:26] = True              # corridor joins them diagonally? no: ends at 25
    info = SimpleNamespace(resolution=1.0, origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)))
    obj = FrontierExplorer.__new__(FrontierExplorer)
    got = obj._reachable_mask(free, [(5.5, 5.5)], info)

    seen = np.zeros_like(free)
    q = deque([(5, 5)])
    seen[5, 5] = True
    while q:
        y, x = q.popleft()
        for ny, nx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
            if 0 <= ny < 40 and 0 <= nx < 40 and free[ny, nx] and not seen[ny, nx]:
                seen[ny, nx] = True
                q.append((ny, nx))
    assert (got == seen).all()
    assert not got[30, 30] and got[10, 22]


@pytest.mark.skipif(frontier_explorer._PATHDIST is None, reason='librosnav_pathdist.so not built')
def test_path_distance_cpp_matches_python_bfs(monkeypatch):
    from types import SimpleNamespace
    rng = np.random.default_rng(3)
    grid = np.where(rng.random((60, 80)) < 0.25, 100, 0).astype(np.int8)
    grid[:5, :] = -1
    info = SimpleNamespace(width=80, height=60, resolution=0.05,
                           origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)))
    msg = SimpleNamespace(info=info, data=grid.flatten().tolist())
    obj = make_bare(_map=msg)
    pos = (40 * 0.05 + 0.025, 30 * 0.05 + 0.025)
    grid[30, 40] = 0
    msg.data = grid.flatten().tolist()
    fast = obj._path_distance_map(pos)
    monkeypatch.setattr(frontier_explorer, '_PATHDIST', None)
    slow = obj._path_distance_map(pos)
    assert np.allclose(fast, slow, equal_nan=False)
    assert np.isfinite(fast).sum() > 100


# ----------------------------------------------------------------------
# Failure forgiveness (benchmark 2026-11-18: builtin quit at 8% after a sim stall)
def test_forgive_failures_clears_blacklist_but_keeps_real_visits():
    obj = make_bare(
        _visited=[(1.0, 1.0), (2.0, 2.0)],
        _blacklisted_visited=[(2.0, 2.0)],
        _failed_frontiers=[{'point': (2.0, 2.0), 'time': 0.0, 'radius': 0.5}],
        _fail_counts=[[2.0, 2.0, 2]],
        _forgive_rounds=0,
    )
    obj._forgive_failures()
    assert obj._visited == [(1.0, 1.0)]
    assert obj._blacklisted_visited == []
    assert obj._failed_frontiers == [] and obj._fail_counts == []
    assert obj._forgive_rounds == 1


def test_rotation_counts_as_progress_not_stuck():
    obj = make_bare(_nav_progress_pose=(0.0, 0.0), _nav_progress_free_cells=100,
                    _nav_progress_yaw=0.0, _local_min_rotation=0.35,
                    _local_min_translation=0.2, _local_min_free_growth=20)
    assert obj._navigation_made_progress((0.0, 0.0), 100, 0.5) is True      # turned ~29 deg
    assert obj._navigation_made_progress((0.0, 0.0), 100, 0.1) is False     # barely moved
    assert obj._navigation_made_progress((0.0, 0.0), 100, -3.0) is True     # large turn, wrap-safe
    assert obj._navigation_made_progress((0.0, 0.0), 100) is False          # no yaw -> old behaviour


def test_relax_suspicious_doubles_ratio_three_times_then_stops():
    obj = make_bare(_suspect_hard_ratio=6.0, _suspect_relax_rounds=0)
    assert [obj._relax_suspicious() for _ in range(4)] == [True, True, True, False]
    assert obj._suspect_hard_ratio == 48.0


def test_true_coverage_note_only_when_area_given():
    assert make_bare(_explorable_m2=0.0)._true_coverage_note(40000, 0.05) == ''
    assert make_bare(_explorable_m2=100.0)._true_coverage_note(20000, 0.05) == ' true=50.0%'
    assert make_bare(_explorable_m2=10.0)._true_coverage_note(20000, 0.05) == ' true=100.0%'   # capped


def _late_explorer(n_suspicious=0, n_failed=0, **attrs):
    """Explorer past the cold start (a goal was reached) whose picker finds nothing usable."""
    pick = {'n_total': 3, 'n_visited': 0, 'n_costmap': 0, 'n_near': 0, 'n_failed': n_failed,
            'n_suspicious': n_suspicious, 'n_unreachable': 0}
    finished = []
    base = dict(_save_proc=None, _navigating=False, _hold_goals_until=0.0, _map=object(),
                _iteration=5, _goals_reached=3, _cold_wait_start=None, _last_status_log=0.0, _scorer='utility',
                _empty_streak=0, _max_empty_wait=1, _last_map_update=1.0, _last_goal_done=0.0,
                _suspect_hard_ratio=6.0, _suspect_relax_rounds=0, _forgive_rounds=0,
                _visited=[], _blacklisted_visited=[], _failed_frontiers=[], _fail_counts=[])
    base.update(attrs)
    e = make_bare(**base)
    e._map_frame_jumped = lambda: False
    e._robot_position = lambda: (0.0, 0.0)
    e._find_frontiers = lambda pos: [{'point': (1.0, 1.0)}]
    e._best_frontier = lambda fr, pos: (None, pick)
    e._confirm_empty = lambda reason: True
    e._finish_exploration = lambda: finished.append(True)
    return e, finished


def test_explore_relaxes_suspicious_instead_of_finishing():
    e, finished = _late_explorer(n_suspicious=2)
    e._explore()
    assert finished == [] and e._suspect_hard_ratio == 12.0 and e._suspect_relax_rounds == 1


def test_explore_finishes_once_relax_rounds_are_spent():
    e, finished = _late_explorer(n_suspicious=2, _suspect_relax_rounds=3)
    e._explore()
    assert finished == [True]


def test_explore_forgives_failures_then_finishes_after_three_rounds():
    e, finished = _late_explorer(n_failed=2)
    for _ in range(3):
        e._explore()
    assert finished == [] and e._forgive_rounds == 3
    e._explore()
    assert finished == [True]


def test_explore_finishes_when_nothing_was_filtered():
    e, finished = _late_explorer()
    e._explore()
    assert finished == [True]


def test_rotation_progress_ignored_when_last_yaw_unknown():
    obj = make_bare(_nav_progress_pose=(0.0, 0.0), _nav_progress_free_cells=100, _nav_progress_yaw=None,
                    _local_min_rotation=0.35, _local_min_translation=0.2, _local_min_free_growth=20)
    assert obj._navigation_made_progress((0.0, 0.0), 100, 1.0) is False


# ----------------------------------------------------------------------
# Cold-start pocket: don't call a tiny map "complete" straight away
# ----------------------------------------------------------------------
def _pocket_node(free_cells, **extra):
    info = type('Info', (), {'resolution': 0.05})()
    attrs = dict(_map=type('Map', (), {'info': info})(), _last_free_cells=free_cells,
                 _pocket_area_m2=15.0, _pocket_wait_start=None, _visited_relax_streak=9,
                 _last_status_log=0.0, _pocket_probe=lambda: None)
    attrs.update(extra)
    return make_bare(**attrs)


def test_tiny_pocket_waits_and_resets_relax_streak():
    node = _pocket_node(3685)
    assert node._wait_out_pocket((0.0, 0.0), 'x') is True
    assert node._visited_relax_streak == 0


def test_large_map_does_not_wait():
    assert _pocket_node(50000)._wait_out_pocket((0.0, 0.0), 'x') is False


def test_pocket_wait_budget_expires():
    node = _pocket_node(3685, _pocket_wait_start=-1000.0)
    assert node._wait_out_pocket((0.0, 0.0), 'x') is False


def test_utility_score_counts_information_gain():
    explorer = make_bare(_scorer='utility', _suspect_ratio=3.0, _suspect_penalty=8.0, _suspect_buffer=1.0,
                         _gain_scale=1.0, _potential_scale=3.0, _info_w=3.0, _current_goal=None,
                         _hyst_r=2.0, _hyst_gain=1.5)
    poor = {'size_m': 1.0, 'info_gain': 0.0, 'point': (1.0, 0.0), 'clearance': 1.0}
    rich = dict(poor, info_gain=2.0)
    assert explorer._score_frontier(rich, 1.0) == pytest.approx(explorer._score_frontier(poor, 1.0) + 6.0)


def test_repeated_failures_suppress_the_whole_area():
    node = make_bare(_failed_frontiers=[], _failed_frontier_cooldown=999.0)
    node._register_area_failure(0.0, 0.0)
    node._register_area_failure(1.0, 0.0)
    node._register_area_failure(9.0, 9.0)
    assert node._recently_failed(0.5, 0.5) is False
    node._register_area_failure(0.5, 0.5)
    assert node._recently_failed(0.5, 1.5) is True
    assert node._recently_failed(5.0, 5.0) is False


def test_goal_time_limit_grows_with_path_length():
    node = make_bare(_goal_timeout=60.0, _expected_speed=0.15)
    assert node._goal_time_limit(1.0) == 60.0
    assert node._goal_time_limit(13.0) == pytest.approx(1.6 * 13.0 / 0.15)
    assert node._goal_time_limit(100.0) == 240.0


def test_stuck_zone_avoids_the_trap_and_backs_up_further_on_repeats():
    node = make_bare(_stuck_zone_radius=1.2, _stuck_zone_s=999.0, _stuck_spots=[])
    assert node._note_stuck((0.0, 0.0)) == 0.3
    assert node._near_stuck(1.0, 0.0) is True
    assert node._near_stuck(3.0, 0.0) is False
    assert node._note_stuck((0.2, 0.0)) == 0.6


def test_stuck_zone_off_by_default():
    node = make_bare()
    assert node._note_stuck((0.0, 0.0)) == 0.3
    assert node._near_stuck(0.0, 0.0) is False


def test_revisit_avoidance_is_off_by_default_and_uses_visited_places():
    assert make_bare(_visited=[(0.0, 0.0)])._beside_visited(0.0, 0.0) is False
    node = make_bare(_revisit_avoid_radius=1.0, _visited=[(0.0, 0.0)])
    assert node._beside_visited(0.8, 0.0) is True
    assert node._beside_visited(2.0, 0.0) is False


def test_viewpoint_compares_far_small_frontiers_too(monkeypatch):
    scripts = os.path.join(os.path.dirname(__file__), '..', 'scripts')
    monkeypatch.syspath_prepend(os.path.realpath(scripts))
    import viewpoint_planner
    seen = {}

    def fake_pick(grid, cells, distances, points, range_cells, min_new=1):
        seen['distances'] = list(distances)
        return None, []

    monkeypatch.setattr(viewpoint_planner, 'pick', fake_pick)
    info = SimpleNamespace(width=10, height=10, resolution=0.05,
                           origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)))
    node = make_bare(_map=SimpleNamespace(info=info, data=[0] * 100))
    pool = [({'point': (0.1, 0.1), 'size_m': 5.0}, 1.0) for _ in range(30)]
    pool.append(({'point': (0.2, 0.2), 'size_m': 0.4}, 25.0))
    node._viewpoint_pick(pool)
    assert 25.0 in seen['distances']


def test_plateau_stop_needs_a_full_quiet_window():
    assert make_bare()._plateau_reached() is False
    flat = make_bare(_plateau_stop_s=100.0, _plateau_min_gain=3.0, _area_history=[(0.0, 50.0), (60.0, 51.0)])
    assert flat._plateau_reached() is False
    flat._area_history = [(0.0, 50.0), (60.0, 51.0), (120.0, 52.0)]
    assert flat._plateau_reached() is True
    flat._area_history = [(0.0, 50.0), (60.0, 60.0), (120.0, 70.0)]
    assert flat._plateau_reached() is False


def test_plateau_stop_ignores_a_window_with_stuck_events():
    flat = make_bare(_plateau_stop_s=100.0, _plateau_min_gain=3.0,
                     _area_history=[(0.0, 50.0), (60.0, 51.0), (120.0, 52.0)], _stuck_times=[70.0])
    assert flat._plateau_reached() is False
    flat._stuck_times = [10.0]
    assert flat._plateau_reached() is True


def test_plateau_stop_ignores_a_window_with_goal_failures():
    flat = make_bare(_plateau_stop_s=100.0, _plateau_min_gain=3.0,
                     _area_history=[(0.0, 50.0), (60.0, 51.0), (120.0, 52.0)], _fail_times=[90.0])
    assert flat._plateau_reached() is False
    flat._fail_times = [10.0]
    assert flat._plateau_reached() is True
    flat._fail_times = []
    assert flat._plateau_reached() is True


def test_register_failure_records_the_time():
    node = make_bare(_fail_counts=[], _max_retries=2, _revisit_r=0.3)
    node._register_area_failure = lambda *a, **k: None
    node._register_failure(1.0, 1.0)
    assert len(node._fail_times) == 1


def test_blacklist_expiry_lets_a_frontier_be_retried():
    import time as _t
    node = make_bare(_blacklist_expiry_s=10.0, _blacklist_times={(1.0, 1.0): _t.monotonic() - 20},
                     _visited=[(1.0, 1.0)], _blacklisted_visited=[(1.0, 1.0)], _fail_counts=[[1.0, 1.0, 2]],
                     _revisit_r=0.3)
    node._expire_blacklist()
    assert node._visited == [] and node._fail_counts == []
    assert make_bare()._expire_blacklist() is None


# --- camera-robot extras (camera_explore.py): both default off, hooks tested here ------------------------

def test_track_blind_penalty_demotes_a_blind_approach_only_when_enabled():
    import sys
    sys.path.append(os.path.join(os.path.dirname(__file__), '..', 'scripts'))
    import camera_explore as ce
    m = ce.TrackQualityMap(cell=0.5, alpha=1.0)
    for x in np.arange(1.0, 4.0, 0.25):
        m.update(x, 0.0, 0.0, 0.0)                       # blind while heading +x along y=0
    base = dict(_scorer='utility', _suspect_ratio=3.0, _suspect_penalty=8.0, _suspect_buffer=1.0,
                _gain_scale=1.0, _potential_scale=3.0, _info_w=3.0, _current_goal=None, _hyst_r=2.0, _hyst_gain=1.5)
    blind_f = {'size_m': 1.0, 'info_gain': 1.0, 'point': (5.0, 0.0), 'clearance': 1.0}
    clear_f = dict(blind_f, point=(5.0, 3.0))
    off = make_bare(**base)
    assert off._score_frontier(blind_f, 1.0) == pytest.approx(off._score_frontier(clear_f, 1.0))
    on = make_bare(_track_map=m, _track_blind_weight=8.0, **base)
    on._robot_position = lambda: (0.0, 0.0)
    assert on._score_frontier(blind_f, 1.0) < on._score_frontier(clear_f, 1.0) - 1.0


def test_goal_yaw_best_view_faces_unknown_and_identity_returns_none():
    unknown = np.zeros((60, 60), bool)
    unknown[:, 40:] = True
    occupied = np.zeros_like(unknown)
    cast = FrontierExplorer._info_gain_fov_cast
    node = make_bare(_goal_yaw_mode='best_view', _goal_yaw_headings=16, _grid_ctx=(unknown, occupied, 0.05, 0.0, 0.0),
                     _info_gain_max_depth=2.0, _info_gain_fov=1.57, _info_gain_angular_res=0.05)
    node._info_gain_fov_cast = lambda *a: cast(node, *a)
    node._robot_position = lambda: (1.0, 1.5)
    node.get_logger = lambda: SimpleNamespace(info=lambda *_: None)
    yaw = node._goal_yaw(1.0, 1.5)                       # goal cell (30, 20): unknown starts 1 m (20 cells) to +x
    assert yaw is not None and abs(yaw) < 0.5
    off = make_bare(_goal_yaw_mode='identity', _grid_ctx=None)
    assert off._goal_yaw(1.0, 1.5) is None


# ----------------------------------------------------------------------
# Failure growth, distance_remaining watchdog, goal switch margin,
# finish reasons, post-goal settle, exploration_status
# ----------------------------------------------------------------------
def test_failed_frontier_growth_bumps_count_and_caps_radius():
    explorer = make_bare(
        _failed_frontiers=[], _failed_frontier_cooldown=120.0,
        _failed_frontier_min_radius=0.75, _failed_frontier_max_radius=1.5,
        _failed_frontier_radius_scale=0.35, _suspect_ratio=3.0,
        _failed_frontier_growth=0.5)
    explorer._remember_failed_frontier((1.0, 2.0))
    explorer._remember_failed_frontier((1.2, 2.0))
    assert len(explorer._failed_frontiers) == 1
    entry = explorer._failed_frontiers[0]
    assert entry['count'] == 2 and entry['radius'] == pytest.approx(1.25)
    explorer._remember_failed_frontier((1.2, 2.0))
    explorer._remember_failed_frontier((1.2, 2.0))
    assert explorer._failed_frontiers[0]['radius'] == pytest.approx(1.5)


def test_failed_frontier_growth_off_appends_separate_entries():
    explorer = make_bare(
        _failed_frontiers=[], _failed_frontier_cooldown=120.0,
        _failed_frontier_min_radius=0.75, _failed_frontier_max_radius=3.0,
        _failed_frontier_radius_scale=0.35, _suspect_ratio=3.0,
        _failed_frontier_growth=0.0)
    explorer._remember_failed_frontier((1.0, 2.0))
    explorer._remember_failed_frontier((1.2, 2.0))
    assert len(explorer._failed_frontiers) == 2


def _fb(dist):
    return SimpleNamespace(feedback=SimpleNamespace(distance_remaining=dist))


def test_nav_stall_watchdog_tracks_best_distance_and_times_out():
    import time
    explorer = make_bare(
        _nav_progress_min_delta=0.15, _nav_stall_timeout=30.0,
        _nav_best_dist=None, _nav_best_dist_time=time.monotonic())
    explorer._feedback_cb(_fb(5.0))
    assert explorer._nav_best_dist == 5.0
    t = explorer._nav_best_dist_time
    explorer._feedback_cb(_fb(4.9))          # < min delta: anchor and clock kept
    assert explorer._nav_best_dist == 5.0 and explorer._nav_best_dist_time == t
    explorer._feedback_cb(_fb(4.0))          # real progress resets clock
    assert explorer._nav_best_dist_time >= t
    assert explorer._navigation_stalled() is False
    explorer._nav_best_dist_time = time.monotonic() - 31.0
    assert explorer._navigation_stalled() is True
    explorer._nav_stall_timeout = 0.0
    assert explorer._navigation_stalled() is False


def test_nav_stall_watchdog_smooth_slow_progress_is_not_a_stall(monkeypatch):
    import time
    now = [1000.0]
    monkeypatch.setattr(time, 'monotonic', lambda: now[0])
    explorer = make_bare(
        _nav_progress_min_delta=0.15, _nav_stall_timeout=30.0,
        _nav_best_dist=None, _nav_best_dist_time=now[0])
    dist = 10.0
    for _ in range(600):                     # 60 s at 10 Hz, 0.02 m per message
        explorer._feedback_cb(_fb(dist))
        assert explorer._navigation_stalled() is False
        dist -= 0.02
        now[0] += 0.1


def test_reset_navigation_progress_clears_best_distance():
    explorer = make_bare(_nav_best_dist=3.0, _nav_best_dist_time=0.0,
                         _map_free_cells=10)
    explorer._robot_position = lambda: (0.0, 0.0)
    explorer._robot_yaw = lambda: 0.0
    explorer._reset_navigation_progress()
    assert explorer._nav_best_dist is None and explorer._nav_best_dist_time > 0.0


def _pick_explorer(margin, current):
    ex = make_bare(
        _failed_frontiers=[], _min_viable_dist=0.1, _min_goal_dist=0.1,
        _goal_switch_margin=margin, _current_goal=current, _scorer='nearest',
        _min_turn_r=0.0, _visited_relax_streak=0, _min_info_gain=0.0,
        _suspect_hard_ratio=6.0, _iteration=1, _robot_yaw=lambda: 0.0)
    ex._expire_blacklist = lambda: None
    ex._path_distance_map = lambda pos: None
    ex._frontier_path_distance = lambda f, pd: f['d']
    ex._already_visited = lambda x, y: False
    ex._costmap_allows = lambda x, y: True
    ex._near_stuck = lambda x, y: False
    ex._beside_visited = lambda x, y: False
    ex._score_frontier = lambda f, d: f['score']
    ex._recently_failed = lambda x, y: False
    return ex


def _fr(x, score):
    return {'point': (x, 0.0), 'd': 1.0, 'score': score, 'size_m': 1.0,
            'info_gain': 0.0}


def test_goal_switch_margin_keeps_incumbent_unless_clearly_beaten():
    frs = [_fr(5.0, 10.0), _fr(9.0, 10.5)]
    ex = _pick_explorer(0.15, (5.0, 0.0))
    assert ex._best_frontier(frs, (0.0, 0.0))[0] == (5.0, 0.0)
    frs = [_fr(5.0, 10.0), _fr(9.0, 12.0)]
    assert ex._best_frontier(frs, (0.0, 0.0))[0] == (9.0, 0.0)
    off = _pick_explorer(0.0, (5.0, 0.0))
    assert off._best_frontier([_fr(5.0, 10.0), _fr(9.0, 10.5)], (0.0, 0.0))[0] == (9.0, 0.0)


class _CapturePub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


def test_finish_exploration_publishes_status_with_reason(monkeypatch):
    import time
    pub = _CapturePub()
    ex = make_bare(
        _save_proc=None, _map_save_path='', _session_path='', _finish_reason='plateau',
        _goals_reached=4, _start_time=time.monotonic() - 10.0, _status_pub=pub,
        _map=SimpleNamespace(info=SimpleNamespace(resolution=0.5)),
        _map_free_cells=100, _explorable_m2=50.0)
    with pytest.raises(SystemExit):
        ex._finish_exploration()
    data = json.loads(pub.msgs[0].data)
    assert data['reason'] == 'plateau' and data['goals_reached'] == 4
    assert data['coverage'] == pytest.approx(0.5) and data['elapsed_s'] >= 10.0


def test_publish_status_defaults_to_unknown_reason_without_publisher():
    ex = make_bare(_goals_reached=0, _start_time=None, _map=None)
    assert ex._publish_status()['reason'] == 'unknown'


def test_post_goal_settle_holds_goals_after_success():
    succ = frontier_explorer.GoalStatus.STATUS_SUCCEEDED
    obj = _result_obj(goal=(-0.06, -0.13), start=(0.0, 0.0), pos=(0.0, 0.0))
    obj._post_goal_settle = 2.0
    obj._result_cb(_Future(succ))
    assert obj._hold_goals_until > time_now() + 1.0


# ----------------------------------------------------------------------
# External fall signal (fall_signal_topic)
# ----------------------------------------------------------------------
class _Handle:
    def __init__(self):
        self.cancelled = 0

    def cancel_goal_async(self):
        self.cancelled += 1


def _fall_bare(topic='/fallen', **kw):
    ev = []
    attrs = dict(
        _fall_topic=topic, _fall_recover_s=5.0, _fall_give_up_s=120.0,
        _fall_signal=False, _fall_since=None, _fall_clear_since=None,
        _navigating=False, _current_goal=None, _current_goal_handle=None,
        _current_frontier_meta=None, _ignore_next_result=False,
        _hold_goals_until=0.0, _finish_reason=None, _iteration=1,
        _failures=[])
    attrs.update(kw)
    obj = make_bare(**attrs)
    obj._xl_event = lambda kind, reason='', goal_id=None, **f: ev.append((kind, reason))
    obj._register_failure = lambda *a, **k: obj._failures.append(a)
    obj._finish_exploration = lambda: (_ for _ in ()).throw(SystemExit(0))
    return obj, ev


def _fall_active_goal(obj):
    h = _Handle()
    obj._navigating = True
    obj._current_goal = (1.0, 2.0)
    obj._current_goal_handle = h
    return h


def test_fall_off_by_default():
    obj, ev = _fall_bare(topic='', _fall_signal=True)
    h = _fall_active_goal(obj)
    assert obj._handle_fall() is False
    assert h.cancelled == 0 and obj._navigating and ev == []


def test_fall_cancels_active_goal_with_distinct_reason():
    obj, ev = _fall_bare()
    h = _fall_active_goal(obj)
    obj._fall_cb(SimpleNamespace(data=True))
    assert obj._handle_fall() is True
    assert h.cancelled == 1 and obj._ignore_next_result
    assert not obj._navigating and obj._current_goal_handle is None
    assert ('cancel', 'fall') in ev


def test_fall_does_not_blacklist_or_count_retry():
    obj, _ = _fall_bare()
    _fall_active_goal(obj)
    obj._fall_signal = True
    obj._handle_fall()
    assert obj._failures == []


def test_fall_holds_goals_until_recovered(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(frontier_explorer.time, 'monotonic', lambda: clock[0])
    obj, ev = _fall_bare()
    _fall_active_goal(obj)
    obj._fall_signal = True
    assert obj._handle_fall() is True
    assert obj._hold_goals_until >= clock[0] + 5.0
    obj._fall_signal = False
    clock[0] += 1.0
    assert obj._handle_fall() is True          # cleared, still inside fall_recover_s
    clock[0] += 3.0
    assert obj._handle_fall() is True
    clock[0] += 2.5                             # 6.5s since cleared
    assert obj._handle_fall() is False
    assert obj._fall_since is None
    assert ('resume', 'fall_recovered') in ev


def test_fall_signal_flicker_restarts_recovery(monkeypatch):
    clock = [0.0]
    monkeypatch.setattr(frontier_explorer.time, 'monotonic', lambda: clock[0])
    obj, _ = _fall_bare()
    obj._fall_signal = True
    obj._handle_fall()
    obj._fall_signal = False
    clock[0] += 4.0
    assert obj._handle_fall() is True
    obj._fall_signal = True
    clock[0] += 0.5
    obj._handle_fall()
    obj._fall_signal = False
    clock[0] += 4.0
    assert obj._handle_fall() is True           # timer restarted, 4s < 5s


def test_fall_give_up_finishes_robot_fallen(monkeypatch):
    clock = [0.0]
    monkeypatch.setattr(frontier_explorer.time, 'monotonic', lambda: clock[0])
    obj, ev = _fall_bare()
    obj._fall_signal = True
    assert obj._handle_fall() is True
    clock[0] += 121.0
    with pytest.raises(SystemExit):
        obj._handle_fall()
    assert obj._finish_reason == 'robot_fallen'
    assert ('finish', 'robot_fallen') in ev


def test_fall_give_up_zero_never_finishes(monkeypatch):
    clock = [0.0]
    monkeypatch.setattr(frontier_explorer.time, 'monotonic', lambda: clock[0])
    obj, _ = _fall_bare(_fall_give_up_s=0.0)
    obj._fall_signal = True
    obj._handle_fall()
    clock[0] += 10000.0
    assert obj._handle_fall() is True
    assert obj._finish_reason is None


def test_fall_no_goal_active_no_cancel_no_event():
    obj, ev = _fall_bare()
    obj._fall_signal = True
    assert obj._handle_fall() is True           # goals held, but nothing to cancel
    assert ev == [] and obj._failures == []


# ----------------------------------------------------------------------
# Goal-timeout cancel logging and all_suppressed finish reason
# ----------------------------------------------------------------------
def test_goal_timeout_cancel_is_logged_with_reason_goal_timeout():
    ev = []
    h = _Handle()
    e = make_bare(
        _save_proc=None, _navigating=True, _hold_goals_until=0.0, _goal_sent_time=0.0,
        _current_goal=(1.0, 2.0), _current_goal_handle=h, _current_frontier_meta={},
        _ignore_next_result=False, _local_min_timeout=40.0, _nav_progress_min_delta=0.15,
        _nav_stall_timeout=30.0, _iteration=3)
    e._handle_fall = lambda: False
    e._map_frame_jumped = lambda: False
    e._goal_time_limit = lambda d: 0.0
    e._xl_event = lambda kind, reason='', goal_id=None, **f: ev.append((kind, reason))
    e._register_failure = lambda *a, **k: None
    e._explore()
    assert ev == [('cancel', 'goal_timeout')]
    assert e._navigating is False


@pytest.mark.parametrize('pick,expected', [
    ({'n_failed': 2}, 'all_suppressed'),
    ({'n_suspicious': 1}, 'all_suppressed'),
    ({'n_failed': 1, 'n_suspicious': 1, 'n_visited': 4}, 'all_suppressed'),
    ({'n_visited': 5, 'n_costmap': 2, 'n_near': 1}, 'no_frontiers'),
    ({}, 'no_frontiers')])
def test_exhausted_reason(pick, expected):
    assert FrontierExplorer._exhausted_reason(pick) == expected


def test_explore_finish_marks_all_suppressed_when_only_suspicious_left():
    e, spins, finished = _cold_explorer()
    e._iteration = 2
    e._goals_reached = 3
    e._forgive_rounds = 3
    e._wait_out_pocket = lambda pos, reason: False
    e._confirm_empty = lambda reason: True
    e._relax_suspicious = lambda: False
    e._xl_event = lambda *a, **k: None
    e._finish_reason = None
    e._explore()
    assert finished == [True] and e._finish_reason == 'all_suppressed'
