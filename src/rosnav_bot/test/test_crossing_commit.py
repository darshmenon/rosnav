"""crossing_commit: commit-to-a-side policy in the kinematic stand-in (hypothesis only, not Gazebo; no ROS)."""
import importlib.util
import os

_S = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'crossing_commit.py')
_spec = importlib.util.spec_from_file_location('crossing_commit', _S)
cm = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cm)


def test_cv_model_freezes_in_head_on_and_only_passes_by_being_walked_through():
    r = cm.run('head_on', 'cv', 30)
    assert r['any_contact'] == 30 and r['clean'] == 0 and r['mean_frozen_s'] > 3


def test_commit_clears_head_on_cleanly_without_freezing():
    r = cm.run('head_on', 'commit', 30)
    assert (r['clean'], r['any_contact'], r['mean_frozen_s']) == (30, 0, 0.0)


def test_commit_does_not_hurt_crossing():
    assert cm.run('crossing', 'commit', 30)['clean'] == cm.run('crossing', 'cv', 30)['clean'] == 30


def test_forced_sidestep_on_any_mover_hurts_crossing():
    # documents why the frozen-timeout is not applied to movers that cross
    assert cm.run('crossing', 'commit+t', 30)['clean'] < 30


def test_velocity_noise_does_not_turn_crossing_movers_into_head_on_commits():
    for noise in (0.1, 0.2):
        c = cm.run('crossing', 'commit', 30, vel_noise=noise)
        v = cm.run('crossing', 'cv', 30, vel_noise=noise)
        assert c['clean'] >= v['clean'] - 1
        assert cm.run('head_on', 'commit', 30, vel_noise=noise)['clean'] == 30


def _held_side_step(pol, n):
    # robot at the origin committed to +y; a mover walks along y = +1.0 toward it, so the held side is bad
    for _ in range(n):
        pol.step((0.0, 0.0, 0.0), (2.0, 1.0), (-0.3, 0.0))


def test_hysteresis_flips_only_after_the_hold_time():
    pol = cm.Policy('commit')
    pol.side = 1.0
    _held_side_step(pol, 8)                     # 0.4 s: under FLIP_HOLD_S
    assert pol.side == 1.0
    _held_side_step(pol, 6)                     # past 0.5 s
    assert pol.side == -1.0


def test_side_is_chosen_away_from_the_mover_and_ties_go_left():
    a = cm.Policy('commit'); b = cm.Policy('commit'); c = cm.Policy('commit')
    for pol, y in ((a, 0.15), (b, -0.15), (c, 0.0)):
        pol.headon_s = 5.0
        pol.step((0.0, 0.0, 0.0), (1.8, y), (-0.4, 0.0))
    assert (a.side, b.side, c.side) == (-1.0, 1.0, 1.0)
