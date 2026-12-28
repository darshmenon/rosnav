"""Feature-quality lost detector core (pure python, no ROS)."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from feature_lost_detector import LostDetector  # noqa: E402


def feed(d, qs, t0=0.0, dt=0.1):
    st = None
    for i, q in enumerate(qs):
        st = d.update(t0 + i * dt, q)
    return st


def test_starts_unknown():
    assert LostDetector().state == 'unknown'


def test_ok_and_weak():
    assert feed(LostDetector(), [1.0]) == 'ok'
    assert feed(LostDetector(), [0.5]) == 'weak'


def test_lost_after_n_frames():
    d = LostDetector(lost_frames=4)
    assert feed(d, [1.0, 0.0, 0.0, 0.0]) == 'ok'
    assert d.update(0.4, 0.0) == 'lost'


def test_single_dropout_ignored():
    d = LostDetector(lost_frames=3)
    assert feed(d, [1.0, 1.0, 0.0, 1.0, 0.0, 0.0, 1.0]) == 'ok'


def test_hysteresis_recovery():
    d = LostDetector(lost_frames=2, ok_frames=3)
    assert feed(d, [0.0, 0.0]) == 'lost'
    assert feed(d, [1.0, 1.0], t0=1.0) == 'lost'       # not enough yet
    assert d.update(1.2, 0.0) == 'lost'                # streak broken
    assert feed(d, [1.0, 1.0, 1.0], t0=2.0) == 'ok'


def test_weak_does_not_recover_when_at_recover_level():
    d = LostDetector(lost_frames=2, ok_frames=2, recover_level=0.5)
    feed(d, [0.0, 0.0])
    assert feed(d, [0.5, 0.5, 0.5], t0=1.0) == 'lost'  # 0.5 is not > recover_level


def test_recover_into_weak():
    d = LostDetector(lost_frames=2, ok_frames=2, recover_level=0.3)
    feed(d, [0.0, 0.0])
    assert feed(d, [0.5, 0.5], t0=1.0) == 'weak'


def test_stale_goes_unknown_via_check():
    d = LostDetector(stale_after_s=1.0)
    feed(d, [1.0])
    assert d.check_stale(0.5) == 'ok'
    assert d.check_stale(2.0) == 'unknown'


def test_stale_goes_unknown_then_restarts_streak():
    d = LostDetector(lost_frames=2, stale_after_s=1.0)
    feed(d, [0.0])
    assert d.update(5.0, 0.0) == 'unknown'             # gap reset the bad streak
    assert d.update(5.1, 0.0) == 'lost'


def test_stale_from_lost():
    d = LostDetector(lost_frames=1, stale_after_s=1.0)
    assert d.update(0.0, 0.0) == 'lost'
    assert d.check_stale(3.0) == 'unknown'


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf'), None, 'x'])
def test_bad_values_ignored(bad):
    d = LostDetector()
    feed(d, [1.0])
    assert d.update(1.0, bad) == 'ok'
    assert d.rejected == 1


def test_nan_does_not_count_toward_lost():
    d = LostDetector(lost_frames=2)
    feed(d, [1.0])
    d.update(0.2, float('nan'))
    d.update(0.3, 0.0)
    assert d.state == 'ok'


def test_out_of_range_clamped():
    d = LostDetector(lost_frames=1)
    assert d.update(0.0, -3.0) == 'lost'
    assert feed(LostDetector(), [7.0]) == 'ok'


def test_time_backwards_rejected():
    d = LostDetector()
    d.update(5.0, 1.0)
    d.update(1.0, 0.0)
    assert d.rejected == 1 and d.state == 'ok'


@pytest.mark.parametrize('n', [1, 3, 8])
def test_lost_frames_param(n):
    d = LostDetector(lost_frames=n)
    assert feed(d, [0.0] * (n - 1) + [1.0]) == 'ok'
    d = LostDetector(lost_frames=n)
    assert feed(d, [0.0] * n) == 'lost'


@pytest.mark.parametrize('lvl,q,expect', [(0.0, 0.1, 'weak'), (0.2, 0.1, 'lost'), (0.2, 0.2, 'lost')])
def test_lost_level_param(lvl, q, expect):
    d = LostDetector(lost_level=lvl, lost_frames=2)
    assert feed(d, [q, q]) == expect


@pytest.mark.parametrize('weak_level,q,expect', [(0.75, 0.6, 'weak'), (0.5, 0.6, 'ok'), (1.0, 1.0, 'ok')])
def test_weak_level_param(weak_level, q, expect):
    assert feed(LostDetector(weak_level=weak_level), [q]) == expect
