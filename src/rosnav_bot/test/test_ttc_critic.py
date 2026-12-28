"""TTC critic, shadow critic and the synthetic study loop (pure numpy, no ROS)."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import crossing_core as core  # noqa: E402
import ttc_critic as tc  # noqa: E402


def straight(v=0.3, n=1, w=0.0):
    u = np.zeros((n, tc.STEPS, 2))
    u[:, :, 0], u[:, :, 1] = v, w
    return tc.rollouts((0.0, 0.0, 0.0), u)


def test_rollout_straight_line():
    tr = straight()
    assert tr[0, -1] == pytest.approx([0.3 * tc.DT * tc.STEPS, 0.0, 0.0])


def test_no_tracks_no_cost():
    assert tc.ttc_cost(straight(), []).tolist() == [0.0]
    assert tc.shadow_cost(straight(), []).tolist() == [0.0]


def test_head_on_mover_is_costly_and_a_far_one_is_free():
    tr = straight()
    assert tc.ttc_cost(tr, [(1.5, 0.0, -0.4, 0.0)])[0] > 50
    assert tc.ttc_cost(tr, [(1.5, 6.0, -0.4, 0.0)])[0] == 0


def test_sooner_collision_costs_more():
    tr = straight()
    soon = tc.ttc_cost(tr, [(1.0, 0.0, -0.4, 0.0)])[0]
    late = tc.ttc_cost(tr, [(2.2, 0.0, -0.4, 0.0)])[0]
    assert soon > late > 0


def test_moving_away_mover_is_free():
    assert tc.ttc_cost(straight(), [(2.0, 0.0, 0.6, 0.0)])[0] == 0


def test_swerving_rollout_cheaper_than_straight_for_a_crossing_mover():
    mover = [(1.2, 1.5, 0.0, -0.45)]               # arrives at the robot's line about when it does
    c = tc.ttc_cost(np.concatenate([straight(), straight(w=0.0, v=0.05)]), mover)
    assert c[0] > c[1]                              # braking beats driving on


def test_ttc_cost_matches_exact_clearance_at_contact():
    tr = straight(v=0.3)
    mover = [(0.0 + 0.45 + 0.25 + 0.28 + 0.1, 0.0, 0.0, 0.0)]       # standing just beyond the swept front
    gaps = tc._gaps(tr, mover)
    last = tr[0, -1]
    exact = core.clearance(tuple(last), mover[0][:2])
    assert gaps[0, -1] <= exact + 0.05 and gaps[0, -1] >= exact - 0.3     # circles over-cover the rectangle a little


def _batch(*speeds):
    """Rollouts from the origin for each (v, w) pair, as one (N, T, 3) batch."""
    return np.concatenate([straight(v=v, w=w) for v, w in speeds])


def test_start_inside_gap_still_has_a_gradient():
    mover = [(0.9, 0.0, 0.0, 0.0)]                  # already within SAFE_GAP of the front at step 0
    assert tc._gaps(straight(v=0.0), mover)[0, 0] < tc.SAFE_GAP
    c = tc.ttc_cost(_batch((0.3, 0.0), (0.05, 0.0), (0.0, 1.0), (0.0, -1.0)), mover)
    assert np.unique(c).size > 1
    assert c[1] < c[0]                              # slowing down beats driving into the mover


def test_deeper_penetration_costs_at_least_as_much():
    tr = straight(v=0.0)
    costs = [tc.ttc_cost(tr, [(x, 0.0, 0.0, 0.0)])[0] for x in (1.2, 1.0, 0.9, 0.8, 0.7)]
    assert all(b >= a for a, b in zip(costs, costs[1:])) and costs[-1] > costs[0]


def test_gaps_is_computed_once_per_call(monkeypatch):
    calls = []
    real = tc._gaps
    monkeypatch.setattr(tc, '_gaps', lambda *a, **k: calls.append(1) or real(*a, **k))
    tc.ttc_cost(straight(), [(1.5, 0.0, -0.4, 0.0)])
    assert len(calls) == 1


def test_cost_is_finite_nonnegative_and_zero_without_violation():
    tr = _batch((0.3, 0.0), (0.1, 0.5), (0.0, 0.0))
    c = tc.ttc_cost(tr, [(1.5, 0.3, -0.4, 0.0)])
    assert np.isfinite(c).all() and (c >= 0).all()
    assert tc.ttc_cost(tr, [(1.5, 6.0, -0.4, 0.0)]).tolist() == [0.0, 0.0, 0.0]


def test_shadow_points_match_the_predictor_rule():
    assert tc.shadow_points((1, 2, 0.02, 0.0)) == [(1, 2)]
    pts = tc.shadow_points((1, 2, 0.4, 0.0))
    assert len(pts) == 4 and pts[-1] == pytest.approx((1.6, 2.0))


def test_shadow_costs_a_path_through_the_projected_mover():
    tr = straight()
    assert tc.shadow_cost(tr, [(1.5, 0.0, -0.4, 0.0)])[0] > 0
    assert tc.shadow_cost(tr, [(1.5, 5.0, -0.4, 0.0)])[0] == 0


def test_controller_is_repeatable_and_rejects_unknown_arm():
    a = tc.Controller('ttc', 1, (5, 0)).step((0, 0, 0), [(1.5, 0.5, -0.3, 0.0)])
    b = tc.Controller('ttc', 1, (5, 0)).step((0, 0, 0), [(1.5, 0.5, -0.3, 0.0)])
    assert a == b
    with pytest.raises(ValueError):
        tc.Controller('x', 0, (5, 0))


def test_trial_is_repeatable_and_valid():
    r1 = tc.run_trial('none', 'crossing', 0, timeout=20)
    assert r1 == tc.run_trial('none', 'crossing', 0, timeout=20) and r1['valid']


def test_verdict_rule():
    def rows(arm, contacts, reached=20, t=30.0):
        return [dict(arm=arm, valid=True, moving_contacts=int(i < contacts), reached=i < reached, time_s=t)
                for i in range(20)]
    base = rows('none', 8)
    assert tc.verdict(base + rows('shadow', 4) + rows('ttc', 5))['shadow']['verdict'] == 'pass'
    v = tc.verdict(base + rows('shadow', 4) + rows('ttc', 5))
    assert v['ttc']['verdict'] == 'fail'                                       # 5 > 50% of 8
    assert tc.verdict(base + rows('shadow', 1, reached=15) + rows('ttc', 1, t=60))['shadow']['verdict'] == 'fail'
    assert tc.verdict(base + rows('shadow', 1) + rows('ttc', 1, t=60))['ttc']['verdict'] == 'fail'
    assert tc.verdict(rows('none', 3) + rows('shadow', 0) + rows('ttc', 0))['ttc']['verdict'].startswith('uninformative')


def test_reactive_arms_brake_for_head_on_and_drive_when_clear():
    for arm in ('stop', 'vo'):
        c = tc.Controller(arm, 0, (5, 0))
        c.step((0, 0, 0), [(1.2, 0.0, -0.4, 0.0)])
        assert tc.Controller(arm, 0, (5, 0)).step((0, 0, 0), [])[0] > 0.1


def test_verdict2_uses_better_baseline():
    def rows(l, c, t=30.0):
        return [dict(label=l, valid=True, moving_contacts=int(i < c), reached=True, time_s=t) for i in range(20)]
    ref, a = tc.verdict2(rows('none', 9) + rows('stop', 3) + rows('vo', 1) + rows('ttcx1.0', 1, 33) + rows('shadowx1.0', 2))
    assert ref == 'vo' and a['ttcx1.0']['verdict'] == 'pass' and a['shadowx1.0']['verdict'].startswith('does not')


def test_shadow_cost_uses_lateral_foot_offset(monkeypatch):
    monkeypatch.setattr(tc, 'FOOT_CIRCLES', ((0.0, 0.5),))
    tr = straight()
    # mover sits 0.5 m to the left of the path: only the lateral foot circle touches it
    assert tc.shadow_cost(tr, [(0.5, 0.5, 0.0, 0.0)])[0] > 0
    # the same mover on the centreline is 0.5 m from the offset circle: outside radius + FOOT_R
    assert tc.shadow_cost(tr, [(0.5, 0.0, 0.0, 0.0)], radius=0.1)[0] == 0
    assert tc.shadow_cost(tr, [(0.5, -0.5, 0.0, 0.0)], radius=0.1)[0] == 0
