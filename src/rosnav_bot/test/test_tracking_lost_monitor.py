"""tracking_lost_monitor state machine: lost after a silent map->odom, recovery, repeats, no false start."""
import importlib.util
import os

_SCRIPT = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'tracking_lost_monitor.py')
_spec = importlib.util.spec_from_file_location('tracking_lost_monitor', _SCRIPT)
tl = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tl)


def test_not_started_is_not_lost():
    assert tl.LostDetector().update(100.0, None) == []


def test_lost_then_recovered_once_each():
    d = tl.LostDetector(lost_after=2.0, repeat_period=5.0)
    assert d.update(10.0, 9.5) == []                 # fresh
    assert d.update(12.6, 9.5) == [True]             # 3.1 s old
    assert d.update(13.0, 9.5) == []                 # still lost, no repeat yet
    assert d.update(18.0, 9.5) == [True]             # repeat after 5 s
    assert d.update(19.0, 18.9) == [False]           # transform is back
    assert d.update(19.5, 19.4) == [] and d.events == 1


def test_short_silence_is_not_lost():
    d = tl.LostDetector(lost_after=2.0)
    assert d.update(11.5, 10.0) == []
