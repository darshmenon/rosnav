"""Crossing / head-on scenario: trial geometry, footprint clearance and scoring."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import crossing_core as core  # noqa: E402


@pytest.mark.parametrize('kind', core.KINDS)
def test_trials_repeat_and_differ_by_seed(kind):
    assert core.make_trial(kind, 3) == core.make_trial(kind, 3)
    assert len({core.make_trial(kind, s)['speed'] for s in range(10)}) > 5


@pytest.mark.parametrize('kind', core.KINDS)
@pytest.mark.parametrize('seed', range(30))
def test_mover_stays_in_the_room_and_off_the_start(kind, seed):
    """empty_room: walls at world x = +-7.9, y = +-4.9; the benchmark spawns the robot at world (-3, 0)."""
    t = core.make_trial(kind, seed)
    (x, y), h = t['start'], t['heading']
    end = (x + t['travel'] * math.cos(h), y + t['travel'] * math.sin(h))
    for px, py in ((x, y), end):
        assert -7.5 < px - 3.0 < 7.5 and -4.5 < py < 4.5
    assert core.clearance((0, 0, 0), (x, y)) > 0.4


def _meets(trial, robot_speed=0.3):
    """Smallest gap if the robot drove straight on at its speed (1 s late) and ignored the mover."""
    (x, y), h, v = trial['start'], trial['heading'], trial['speed']
    gaps = []
    for i in range(600):
        t = i * 0.05
        walked = min(v * t, trial['travel'])
        gaps.append(core.clearance((min(max(t - 1.0, 0) * robot_speed, trial['goal'][0]), 0, 0),
                                   (x + walked * math.cos(h), y + walked * math.sin(h))))
    return min(gaps)


@pytest.mark.parametrize('kind', core.KINDS)
def test_most_trials_force_an_encounter(kind):
    gaps = [_meets(core.make_trial(kind, s)) for s in range(10)]
    assert sum(g < 0.3 for g in gaps) >= 7, [round(g, 2) for g in gaps]


def test_unknown_kind():
    with pytest.raises(ValueError):
        core.make_trial('sideways', 0)


@pytest.mark.parametrize('mover,gap', [((1.0, 0.0), 0.30), ((-0.6, 0.0), 0.25), ((0.2, 0.75), 0.25),
                                       ((0.45, 0.0), -0.25), ((0.2, 0.0), -0.50)])
def test_clearance_uses_the_footprint(mover, gap):
    assert core.clearance((0, 0, 0), mover) == pytest.approx(gap)


def test_clearance_turns_with_the_robot():
    assert core.clearance((0, 0, math.pi / 2), (0.0, 1.0)) == pytest.approx(0.30)


def _drive(robot_at, mover_at, seconds=20.0, goal=(3.0, 0.0), timeout=60.0):
    s = core.Score(goal)
    for i in range(int(seconds * 20) + 1):
        t = i / 20
        s.add(t, robot_at(t), mover_at(t))
    return s.result(timeout)


FAR = lambda t: (1.5, 3.0)  # noqa: E731


def test_clean_run_is_a_success():
    r = _drive(lambda t: (min(0.3 * t, 3.0), 0, 0), FAR)
    assert r['success'] and r['contacts'] == 0 and r['time_s'] == pytest.approx(8.85, abs=0.1) and r['frozen_s'] == 0
    assert not r['interaction']


def test_driving_into_the_mover_fails():
    r = _drive(lambda t: (min(0.3 * t, 3.0), 0, 0), lambda t: (1.5, 0.0))
    assert r['reached'] and not r['success'] and r['contacts'] == 1 and r['moving_contacts'] == 1


def test_being_hit_while_standing_still_is_not_the_robots_failure():
    def robot(t):
        return (0, 0, 0) if t < 8 else (min(0.3 * (t - 8), 3.0), 0, 0)
    r = _drive(robot, lambda t: (0.7, 0.0) if 2 < t < 4 else (0.7, 3.0))
    assert r['success'] and r['contacts'] == 1 and r['moving_contacts'] == 0 and r['frozen_s'] > 6


def test_a_stopped_robot_that_is_pushed_is_not_driving():
    s = core.Score((3.0, 0.0))
    for i in range(100):
        x = -0.02 * i                                    # bulldozed backwards, no command
        s.add(i / 20, (x, 0, 0), (x + 0.65, 0.0), driving=False)
    assert s.contacts == 1 and s.moving_contacts == 0


def test_bouncing_touches_are_one_contact_judged_at_its_start():
    s = core.Score((3.0, 0.0))
    for i in range(100):
        s.add(i / 20, (0, 0, 0), (0.69 if i % 2 else 0.71, 0.0), driving=i > 10)
    assert s.contacts == 1 and s.moving_contacts == 0
    s.add(8.0, (0, 0, 0), (0.6, 0.0), driving=True)
    assert s.contacts == 2 and s.moving_contacts == 1


def test_turning_into_the_mover_counts_as_moving():
    r = _drive(lambda t: (0, 0, 0.3 * t), lambda t: (0.0, 0.45) if t > 2 else (0.0, 3.0), seconds=3)
    assert r['moving_contacts'] >= 1


def test_not_arriving_in_time_fails():
    r = _drive(lambda t: (0.03 * t, 0, 0), FAR, seconds=70)
    assert not r['success'] and not r['reached']


def test_summary_leaves_invalid_trials_out_of_the_rates():
    ok = dict(arm='dwb', kind='crossing', valid=True, success=True, moving_contacts=0, contacts=0, interaction=True,
              min_clearance_m=0.4, frozen_s=2.0)
    table = core.summarize([ok, dict(ok, success=False, moving_contacts=1, contacts=1, min_clearance_m=-0.1),
                            dict(arm='dwb', kind='crossing', valid=False)])
    assert '| dwb | crossing | 2 | 1 | 1/2 | 1/2 | 1/2 | 0/2 | 0.15 | 2.0 |' in table


def test_score_records_personal_space_seconds():
    sc = core.Score((5.0, 0.0))
    for i in range(5):                       # robot stands still, mover 0.6 m ahead of the footprint front: gap ~0.35 < 0.5
        sc.add(i * 1.0, (0.0, 0.0, 0.0), (1.05, 0.0), driving=False)
    sc.add(5.0, (0.0, 0.0, 0.0), (5.0, 3.0), driving=False)
    assert sc.result(60)['personal_space_s'] == 4.0
