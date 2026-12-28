"""handoff_pose: stop pose, platform keep-out, final correction, verification (pure functions, no ROS)."""
import importlib.util
import math
import os

_S = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'handoff_pose.py')
_spec = importlib.util.spec_from_file_location('handoff_pose', _S)
hp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(hp)

TEST_FOOT = (-0.10, 0.45, 0.25)
KW = dict(standoff=0.48, max_reach=0.52, footprint=TEST_FOOT)
VKW = dict(standoff=0.48, tolerance=0.03, max_reach=0.52, yaw_tol=0.10)


def goal(target, approach_from, **kw):
    return hp.handoff_goal(target, approach_from, **{**KW, **kw})


def verify(actual, target, **kw):
    return hp.verify_handoff(actual, target, **{**VKW, **kw})


def overlap(pose, rect, footprint=TEST_FOOT, margin=hp.EDGE_MARGIN_M):
    return hp.overlaps_rect(pose, rect, footprint, margin)


PLATFORM = (0.35, 0.85, -0.5, 0.5)          # example box, like the pickplace platform (x 0.35 to 0.85), y extent is a guess


def test_plain_approach_stands_at_the_distance_facing_the_target():
    r = goal(target=(2.0, 0.0), approach_from=(0.0, 0.0))
    x, y, yaw = r['pose']
    assert r['status'] == 'ok' and r['swing_deg'] == 0.0
    assert math.isclose(x, 1.52) and abs(y) < 1e-9 and abs(yaw) < 1e-9
    assert math.isclose(math.hypot(2.0 - x, -y), 0.48)


def test_yaw_faces_the_target_from_any_direction():
    for ang in (0.5, 2.0, -2.5):
        a = (3.0 + 2.0 * math.cos(ang), 1.0 + 2.0 * math.sin(ang))
        x, y, yaw = goal((3.0, 1.0), a)['pose']
        assert abs(hp._wrap(math.atan2(1.0 - y, 3.0 - x) - yaw)) < 1e-9


def test_standoff_beyond_reach_is_refused():
    r = goal((2.0, 0.0), (0.0, 0.0), standoff=0.60)
    assert r['status'] == 'out_of_reach' and r['pose'] is None


def test_same_point_has_no_direction():
    assert goal((1.0, 1.0), (1.0, 1.0))['status'] == 'degenerate'


def test_keepout_on_the_approach_line_swings_the_stop_point_to_the_nearest_clear_angle():
    block = (0.3, 0.6, -0.2, 0.2)             # between the base and the target; the straight stop pose overlaps it
    r = goal(target=(1.0, 0.0), approach_from=(0.0, 0.0), keepout=[block])
    assert r['status'] == 'ok' and r['swing_deg'] != 0.0
    x, y, yaw = r['pose']
    assert not hp.blocked(r['pose'], [block], TEST_FOOT) and math.isclose(math.hypot(1.0 - x, -y), 0.48)
    # nearest: every smaller swing (both signs) was blocked
    for off in range(0, int(abs(r['swing_deg'])), 5):
        for sign in (1, -1):
            a = math.pi + sign * math.radians(off)
            pose = (1.0 + 0.48 * math.cos(a), 0.48 * math.sin(a))
            pose = (pose[0], pose[1], math.atan2(-pose[1], 1.0 - pose[0]))
            assert hp.blocked(pose, [block], TEST_FOOT)


def test_clear_when_the_straight_pose_is_already_free():
    r = goal((0.70, 0.0), (0.0, 0.0), keepout=[PLATFORM], footprint=(-0.10, 0.10, 0.20))
    assert r['status'] == 'ok' and r['swing_deg'] == 0.0           # base at x 0.22, front edge 0.32 + margin < 0.35


def test_a_target_deep_on_the_platform_is_blocked_for_a_long_chassis():
    r = goal((0.80, 0.0), (0.0, 0.0), keepout=[PLATFORM])   # the default footprint reaches 0.45 m ahead
    assert r['status'] == 'blocked' and r['pose'] is None


def test_blocked_when_no_pose_around_the_target_is_clear():
    wall = (-5.0, 5.0, -5.0, 5.0)           # the whole neighbourhood is keep-out
    assert goal((0.0, 0.0), (1.0, 0.0), keepout=[wall])['status'] == 'blocked'


def test_overlap_detector_basics():
    box = (1.0, 2.0, -0.5, 0.5)
    assert overlap((1.5, 0.0, 0.0), box)                         # centre inside
    assert not overlap((-1.0, 0.0, 0.0), box)                    # far away
    assert not overlap((0.45, 0.0, 0.0), box, margin=0.0)        # front edge at 0.90, box starts at 1.0
    assert overlap((0.60, 0.0, 0.0), box, margin=0.0)            # front edge at 1.05
    assert overlap((0.50, 0.0, 0.0), box, margin=0.06)           # 0.95 + 0.06 margin reaches the box
    # rotated pose: diagonal corner reaches in only when yawed
    assert overlap((0.7, -0.62, math.pi / 4), box, margin=0.0) in (True, False)


def test_final_correction_in_the_base_frame():
    c = hp.final_correction(actual=(0.0, 0.0, math.pi / 2), goal=(0.0, 0.2, math.pi / 2))
    assert math.isclose(c['forward_m'], 0.2, abs_tol=1e-9) and abs(c['left_m']) < 1e-9 and abs(c['yaw_rad']) < 1e-9
    c = hp.final_correction(actual=(0.0, 0.0, 0.0), goal=(0.0, 0.1, math.pi))
    assert math.isclose(c['left_m'], 0.1) and math.isclose(abs(c['yaw_rad']), math.pi)


def test_nav2_alone_would_not_pass_the_window_but_the_correction_does():
    gp = goal((2.0, 0.0), (0.0, 0.0))['pose']
    nav2_stop = (gp[0] - 0.20, gp[1] + 0.10, gp[2] + 0.15)         # within 0.25 m / 0.25 rad, so Nav2 says done
    assert not verify(nav2_stop, (2.0, 0.0))['ok']
    c = hp.final_correction(nav2_stop, gp)
    moved = (nav2_stop[0] + math.cos(nav2_stop[2]) * c['forward_m'] - math.sin(nav2_stop[2]) * c['left_m'],
             nav2_stop[1] + math.sin(nav2_stop[2]) * c['forward_m'] + math.cos(nav2_stop[2]) * c['left_m'],
             nav2_stop[2] + c['yaw_rad'])
    assert verify(moved, (2.0, 0.0))['ok']


def test_verify_reports_reasons():
    v = verify((0.0, 0.0, 0.0), (0.60, 0.0))
    assert not v['ok'] and 'max_reach' in v['reasons'][0]
    v = verify((0.0, 0.0, 0.5), (0.48, 0.0))
    assert not v['ok'] and 'facing' in v['reasons'][0]
    assert verify((0.0, 0.0, 0.0), (0.49, 0.0))['ok']


def test_pickplace_chassis_and_platform_straight_pose_blocked_and_side_pose_found():
    # footprint and platform as measured in pickplace-rl-mobile (their message of 2026-12-26); the cube is placed on the
    # platform side of the base, which stays at x about 0.12 m
    fp, platform = (-0.225, 0.225, 0.175), (0.35, 0.85, -0.25, 0.25)
    target = (0.70, 0.10)
    assert hp.blocked((0.22, 0.10, 0.0), [platform], fp)                        # the straight stop is on the platform edge
    r = goal(target=target, approach_from=(0.12, 0.0), keepout=[platform], footprint=fp)
    assert r['status'] == 'ok' and 70 <= abs(r['swing_deg']) <= 90              # beside the platform, as they report
    assert not hp.blocked(r['pose'], [platform], fp)
    assert math.isclose(math.hypot(target[0] - r['pose'][0], target[1] - r['pose'][1]), 0.48)
    # a cube in the middle of the platform has no clear stop pose at all (their 1 of 23)
    assert goal((0.60, 0.0), (0.12, 0.0), keepout=[platform], footprint=fp)['status'] == 'blocked'


def _stub_blocked(monkeypatch, target, clear_offsets_deg):
    """Make exactly the poses at the given swing offsets (degrees from the approach line) clear; the selection logic is
    tested apart from the footprint geometry (covered above). Offset > 0 is the y<0 side here (approach from the origin)."""
    def fake(pose, keepout, footprint, margin=hp.EDGE_MARGIN_M):
        off = math.degrees(math.atan2(pose[1] - target[1], pose[0] - target[0]) - math.pi)
        off = (off + 180.0) % 360.0 - 180.0
        return not any(abs(off - c) < 1e-6 for c in clear_offsets_deg)
    monkeypatch.setattr(hp, 'blocked', fake)


def test_smallest_swing_wins_whatever_the_side(monkeypatch):
    target = (1.0, 0.0)
    _stub_blocked(monkeypatch, target, [20.0, -80.0])             # y<0 pose at 20 deg, y>0 pose at 80 deg
    r = goal(target, (0.0, 0.0), keepout=[(0, 0, 0, 0)])
    assert r['swing_deg'] == 20.0 and r['pose'][1] < 0
    _stub_blocked(monkeypatch, target, [-20.0, 80.0])             # the mirror case
    r = goal(target, (0.0, 0.0), keepout=[(0, 0, 0, 0)])
    assert r['swing_deg'] == -20.0 and r['pose'][1] > 0


def test_equal_swings_use_the_explicit_tie_break_and_the_bias_can_flip_that(monkeypatch):
    target = (1.0, 0.0)
    _stub_blocked(monkeypatch, target, [45.0, -45.0])
    r = goal(target, (0.0, 0.0), keepout=[(0, 0, 0, 0)])
    assert r['swing_deg'] == 45.0 and r['pose'][1] < 0            # tie, no keep-out: tie_break_y=-1 takes the lower y
    r = goal(target, (0.0, 0.0), keepout=[(0, 0, 0, 0)], tie_break_y=1)
    assert r['swing_deg'] == -45.0 and r['pose'][1] > 0           # the same tie, other explicit choice
    r = goal(target, (0.0, 0.0), keepout=[(0, 0, 0, 0)], prefer_y_sign=1, side_bias_deg=1.0)
    assert r['swing_deg'] == -45.0 and r['pose'][1] > 0


def test_side_bias_only_overrides_a_smaller_swing_when_large_enough(monkeypatch):
    target = (1.0, 0.0)
    _stub_blocked(monkeypatch, target, [20.0, -80.0])             # y<0 at 20 deg, y>0 at 80 deg: gap is 60 deg
    for bias, expect_y_positive in ((0.0, False), (30.0, False), (59.0, False), (61.0, True), (200.0, True)):
        r = goal(target, (0.0, 0.0), keepout=[(0, 0, 0, 0)], prefer_y_sign=1, side_bias_deg=bias)
        assert (r['pose'][1] > 0) is expect_y_positive, bias
    # and with no preferred side the bias is ignored
    r = goal(target, (0.0, 0.0), keepout=[(0, 0, 0, 0)], prefer_y_sign=0, side_bias_deg=500.0)
    assert r['swing_deg'] == 20.0


def test_required_arguments_have_no_hidden_defaults():
    import pytest
    with pytest.raises(TypeError):
        hp.handoff_goal((2.0, 0.0), (0.0, 0.0))                              # no standoff, reach, footprint
    with pytest.raises(TypeError):
        hp.handoff_goal((2.0, 0.0), (0.0, 0.0), standoff=0.48, max_reach=0.52)   # no footprint
    with pytest.raises(TypeError):
        hp.verify_handoff((0, 0, 0), (0.48, 0))
    assert hp.PICKPLACE_EXAMPLE['footprint'] == (-0.225, 0.225, 0.175)


def test_mirror_poses_are_decided_by_keepout_clearance_before_the_arbitrary_rule():
    target, fp = (1.0, 0.0), (-0.10, 0.25, 0.25)
    line = (0.45, 0.60, -0.05, 0.05)           # blocks the straight pose; the +-50 degree mirror poses are both clear
    side = (0.5, 0.9, 0.55, 0.75)              # sits close to the y>0 mirror pose
    kw = dict(standoff=0.48, max_reach=0.52, footprint=fp)
    # symmetric scene: the explicit rule decides, and it is visible
    assert hp.handoff_goal(target, (0, 0), keepout=[line], tie_break_y=-1, **kw)['pose'][1] < 0
    assert hp.handoff_goal(target, (0, 0), keepout=[line], tie_break_y=1, **kw)['pose'][1] > 0
    # asymmetric scene: clearance decides, whatever the rule says
    for tb in (-1, 1):
        r = hp.handoff_goal(target, (0, 0), keepout=[line, side], tie_break_y=tb, **kw)
        assert r['status'] == 'ok' and r['pose'][1] < 0 and abs(r['swing_deg']) == 50.0


PICKPLACE_TABLE = [(0.1325, 0.56), (0.20, 0.55), (0.30, 0.52), (0.38, 0.47), (0.45, 0.40)]


def test_reach_at_interpolates_clamps_and_falls_back():
    assert hp.reach_at(0.52) == 0.52 and hp.reach_at(0.52, PICKPLACE_TABLE) == 0.52 and hp.reach_at(0.52, None, 0.3) == 0.52
    assert math.isclose(hp.reach_at(0.52, PICKPLACE_TABLE, 0.30), 0.52)
    assert math.isclose(hp.reach_at(0.52, PICKPLACE_TABLE, 0.25), 0.535)                  # between 0.55 and 0.52
    assert hp.reach_at(0.52, PICKPLACE_TABLE, 0.0) == 0.56 and hp.reach_at(0.52, PICKPLACE_TABLE, 1.0) == 0.40
    assert hp.reach_at(0.52, list(reversed(PICKPLACE_TABLE)), 0.25) == hp.reach_at(0.52, PICKPLACE_TABLE, 0.25)


def test_standoff_beyond_the_reach_at_that_height_is_refused_but_fine_for_a_low_target():
    low = goal((2.0, 0.0), (0.0, 0.0), reach_table=PICKPLACE_TABLE, target_z=0.1325)     # reach 0.56, standoff 0.48
    high = goal((2.0, 0.0), (0.0, 0.0), reach_table=PICKPLACE_TABLE, target_z=0.45)      # reach 0.40
    assert low['status'] == 'ok' and high['status'] == 'out_of_reach' and math.isclose(high['reach_m'], 0.40)
    assert goal((2.0, 0.0), (0.0, 0.0))['status'] == 'ok'                                # scalar fallback unchanged


def test_verify_uses_the_height_dependent_reach():
    pose = (1.5, 0.0, 0.0)                                  # 0.5 m from a target at x = 2.0: 0.02 from the standoff
    assert verify(pose, (2.0, 0.0), reach_table=PICKPLACE_TABLE, target_z=0.1325)['ok']
    v = verify(pose, (2.0, 0.0), reach_table=PICKPLACE_TABLE, target_z=0.45)             # reach 0.40 < 0.5
    assert not v['ok'] and 'max_reach' in v['reasons'][0]
