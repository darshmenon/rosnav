"""track_quality_report CLI with the bag reader stubbed (rosbag2_py not needed), plus trackability_map import."""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import track_quality_report as tq  # noqa: E402


def run(monkeypatch, capsys, series, *extra):
    monkeypatch.setattr(tq, 'read_series', lambda bag, topic: series)
    monkeypatch.setattr(sys, 'argv', ['x', 'bag', *extra])
    rc = tq.main()
    return rc, capsys.readouterr().out


def test_text_report(monkeypatch, capsys):
    vals = [1, 1, 0, 0, 1, 0, 1, 0.5]
    ts = [0, 1, 2, 3, 4, 5, 6, 7]
    rc, out = run(monkeypatch, capsys, (vals, ts))
    assert rc == 0
    assert '8 samples' in out and '2 lost events' in out and 'longest 1.0 s' in out
    assert 'tracked 50%' in out and 'lost 38%' in out


def test_json_report(monkeypatch, capsys):
    rc, out = run(monkeypatch, capsys, ([1, 0, 0, 1], [0, 1, 2, 3]), '--json')
    d = json.loads(out)
    assert d['samples'] == 4 and d['lost_events'] == 1 and d['longest_lost'] == 1.0


def test_empty_series_returns_1(monkeypatch, capsys):
    rc, out = run(monkeypatch, capsys, ([], []))
    assert rc == 1 and 'no /track_quality messages' in out


def test_custom_topic_in_message(monkeypatch, capsys):
    rc, out = run(monkeypatch, capsys, ([], []), '--topic', '/foo')
    assert '/foo' in out


def test_trackability_map_importable_without_ros():
    """trackability_map.py only imports rclpy inside main(); module import must stay ROS-free."""
    import trackability_map as tm
    assert callable(tm.main) and hasattr(tm, 'TrackabilityGrid')
