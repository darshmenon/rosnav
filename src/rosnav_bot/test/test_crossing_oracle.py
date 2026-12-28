"""crossing_oracle: the scenarios are passable by some behaviour under crossing_core's judge (no ROS)."""
import importlib.util
import os

_S = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'crossing_oracle.py')
_spec = importlib.util.spec_from_file_location('crossing_oracle', _S)
co = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(co)


def test_head_on_is_passable_by_an_oracle_sidestep_with_no_contact_and_no_freezing():
    r = co.run('head_on', 'sidestep', 30)
    assert (r['success'], r['any_contact'], r['mean_frozen_s']) == (30, 0, 0.0)


def test_driving_straight_always_fails_both_kinds():
    for kind in ('crossing', 'head_on'):
        r = co.run(kind, 'straight', 30)
        assert r['success'] == 0 and r['moving_contacts'] == 30


def test_crossing_is_passable_by_waiting():
    r = co.run('crossing', 'wait', 30)
    assert (r['success'], r['any_contact']) == (30, 0)


def test_waiting_in_head_on_only_passes_by_being_walked_through():
    # the judge ignores a contact that starts while the robot is stopped; here that is every trial
    r = co.run('head_on', 'wait', 30)
    assert r['success'] == 30 and r['any_contact'] == 30


def test_same_seed_same_result():
    assert co.run('head_on', 'sidestep', 10) == co.run('head_on', 'sidestep', 10)
