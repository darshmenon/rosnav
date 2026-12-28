"""commit_side logic and the commit_side option of dynamic_obstacle_predictor, on synthetic tracks (no ROS graph)."""
import importlib.util
import os
import sys
import types

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import commit_side as cs  # noqa: E402

pytest.importorskip('rclpy')
import dynamic_obstacle_predictor as dop  # noqa: E402

ROBOT = (0.0, 0.0, 0.0)
HEAD_ON = {'id': 7, 'x': 1.8, 'y': 0.15, 'vx': -0.4, 'vy': 0.0}
CROSSING = {'id': 8, 'x': 2.0, 'y': 2.0, 'vx': 0.0, 'vy': -0.4}


def run(c, tracks, seconds, step=0.3, t0=0.0, robot=ROBOT):
    t, out = t0, {}
    for _ in range(int(seconds / step) + 1):
        out = c.update(t, robot, tracks)
        t += step
    return out


def test_head_on_commits_away_from_the_mover_after_one_second():
    c = cs.CommitSide()
    assert run(c, [HEAD_ON], 0.6) == {}                  # under HEADON_HOLD_S
    assert run(c, [HEAD_ON], 2.0, t0=0.9) == {7: -1.0}   # mover on the +y side: robot goes -y


def test_tie_goes_left_and_other_lean_goes_right():
    assert run(cs.CommitSide(), [dict(HEAD_ON, y=0.0)], 2.0) == {7: 1.0}
    assert run(cs.CommitSide(), [dict(HEAD_ON, y=-0.15)], 2.0) == {7: 1.0}


def test_crossing_and_far_movers_never_commit():
    assert run(cs.CommitSide(), [CROSSING], 6.0) == {}
    assert run(cs.CommitSide(), [dict(HEAD_ON, x=9.0)], 3.0) == {}


def test_commitment_ends_when_the_mover_is_behind_and_when_the_track_vanishes():
    c = cs.CommitSide()
    assert run(c, [HEAD_ON], 2.0) == {7: -1.0}
    assert c.update(10.0, ROBOT, [dict(HEAD_ON, x=-1.0)]) == {}      # passed
    c = cs.CommitSide()
    run(c, [HEAD_ON], 2.0)
    assert c.update(5.0, ROBOT, []) == {}


def test_hysteresis_flips_only_after_the_hold_time():
    c = cs.CommitSide()
    c.tracks[7] = st = cs._TrackState()
    st.side, st.v_est = 1.0, (-0.3, 0.0)
    mover = dict(id=7, x=2.0, y=1.0, vx=-0.3, vy=0.0)   # walking along the held (+y) side
    c.update(0.0, ROBOT, [mover]); c.update(0.3, ROBOT, [mover])
    assert c.sides() == {7: 1.0}                          # 0.3 s of bad gap: no flip
    c.update(0.6, ROBOT, [mover]); c.update(0.9, ROBOT, [mover])
    assert c.sides() == {7: -1.0}


def test_closed_side_copies_go_to_the_side_the_robot_does_not_take():
    centers = cs.closed_side_centers((0.0, 0.0, 0.0), [(2.0, 0.0)], side=-1.0)   # robot goes right (-y)
    assert [round(y, 2) for _, y in centers] == [0.8, 1.6]                         # closed side is left (+y)
    centers = cs.closed_side_centers((0.0, 0.0, 1.5707963), [(0.0, 2.0)], side=1.0)  # facing +y, left is -x
    assert all(x > 0.7 for x, _ in centers)


class _Clock:
    def __init__(self):
        self.t = 0.0

    def now(self):
        return types.SimpleNamespace(nanoseconds=int(self.t * 1e9),
                                     to_msg=lambda: __import__('builtin_interfaces.msg', fromlist=['Time']).Time())


def make_node(tracks, commit):
    n = object.__new__(dop.DynamicObstaclePredictor)
    n.__dict__.update(_map_frame='map', _resolution=0.1, _obstacle_radius=0.35, _horizon=1.5, _steps=3,
                      _padding=0.5, _min_speed=0.05, _tracks=tracks, _commit=cs.CommitSide() if commit else None,
                      _last_sides={})
    n.published, n.clock = [], _Clock()
    n._pub = types.SimpleNamespace(publish=n.published.append)
    n.get_clock = lambda: n.clock
    n.get_logger = lambda: types.SimpleNamespace(info=lambda *_: None)
    n._robot_pose = lambda: ROBOT
    return n


def cell(grid, x, y):
    col = int((x - grid.info.origin.position.x) / grid.info.resolution)
    row = int((y - grid.info.origin.position.y) / grid.info.resolution)
    if not (0 <= col < grid.info.width and 0 <= row < grid.info.height):
        return 0                       # outside the mask rectangle = nothing marked
    return grid.data[row * grid.info.width + col]


def publish_after(n, seconds):
    for _ in range(int(seconds / 0.3) + 1):
        n.clock.t += 0.3
        n._publish_mask()
    return n.published[-1]


def test_default_off_mask_is_unchanged_and_never_asks_for_a_robot_pose():
    n = make_node([HEAD_ON], commit=False)
    n._robot_pose = lambda: (_ for _ in ()).throw(AssertionError('robot pose used'))
    off = publish_after(n, 2.0)
    ref = make_node([HEAD_ON], commit=False)
    ref._publish_mask()
    assert list(off.data) == list(ref.published[-1].data)


def test_committed_mask_closes_one_side_and_leaves_the_chosen_lane_open():
    n = make_node([HEAD_ON], commit=True)
    grid = publish_after(n, 2.0)
    # mover on the +y side -> robot goes right (y = -1.0): that lane stays free, the +y side is closed
    assert cell(grid, 2.0, -1.0) == 0
    assert grid.info.origin.position.y > -1.0          # the mask does not reach into the chosen lane at all
    assert cell(grid, 2.0, 0.9) == 100 or cell(grid, 1.9, 0.9) == 100
    assert cell(grid, 1.5, 1.6) == 100 or cell(grid, 1.4, 1.6) == 100


def test_crossing_track_mask_is_the_same_with_the_option_on():
    on = make_node([CROSSING], commit=True)
    g_on = publish_after(on, 3.0)
    off = make_node([CROSSING], commit=False)
    g_off = publish_after(off, 3.0)
    assert list(g_on.data) == list(g_off.data)


def test_no_robot_pose_means_no_commitment():
    n = make_node([HEAD_ON], commit=True)
    n._robot_pose = lambda: None
    on = publish_after(n, 2.0)
    off = make_node([HEAD_ON], commit=False)
    off._publish_mask()
    assert list(on.data) == list(off.published[-1].data)


def test_agrees_with_the_standin_policy_on_the_side_choice():
    spec = importlib.util.spec_from_file_location(
        'crossing_commit', os.path.join(os.path.dirname(__file__), '..', 'scripts', 'crossing_commit.py'))
    ccm = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ccm)
    for y in (0.15, -0.15, 0.0, 0.1):
        pol = ccm.Policy('commit')
        pol.headon_s = 5.0
        pol.step((0.0, 0.0, 0.0), (1.8, y), (-0.4, 0.0))
        c = cs.CommitSide()
        got = run(c, [dict(HEAD_ON, y=y)], 2.0)
        assert got == {7: pol.side}, y


def test_commit_info_records_time_and_distance_at_commit():
    c = cs.CommitSide()
    run(c, [HEAD_ON], 2.0)
    info = c.commit_info()[7]
    assert info['side'] == -1.0 and 0.9 <= info['t'] <= 2.0
    assert abs(info['dist_m'] - 1.81) < 0.05             # mover 1.8 m ahead, 0.15 m to the side
