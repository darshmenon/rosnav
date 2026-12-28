"""coverage_timeline entries carry the cumulative path length (no ROS graph needed)."""
import importlib.util
import logging
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')

_SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'benchmark.py'
_spec = importlib.util.spec_from_file_location('benchmark_under_test', _SCRIPT)
bm = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bm)


def _bench(monkeypatch):
    b = bm.SlamBenchmark.__new__(bm.SlamBenchmark)
    b._start = time.time() - 10.0
    b._res = 0.05
    b._samples = []
    b._sample_path_m = []
    b._converged_at = None
    b._converge_threshold = 0.99
    b._path_m = 0.0
    b._odom_prev = None
    b._duration = 60
    b._explorable_m2 = 0.0
    b._out_dir = '/nonexistent'
    b._label = 'unit'
    b.done = False
    b.get_logger = lambda: logging.getLogger('bench-test')
    written = {}
    monkeypatch.setattr(bm, '_write_report', lambda out, label, mode, report, log: written.update(report))
    return b, written


def _grid(free=50, occ=10, unk=40):
    return SimpleNamespace(data=[0] * free + [100] * occ + [-1] * unk,
                           info=SimpleNamespace(resolution=0.05))


def _odom(x, y):
    return SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=x, y=y))))


def _drive(b, x0, dist, step=0.5):
    """Drive along +x from x0 in steps below path_step's 1 m odom-jump guard; return the new x."""
    x = x0
    for _ in range(int(round(dist / step))):
        x += step
        b._slam_odom_cb(_odom(x, 0.0))
    return x


def test_timeline_has_cumulative_path_length(monkeypatch):
    b, written = _bench(monkeypatch)
    b._map_cb(_grid())                       # nothing driven yet
    b._slam_odom_cb(_odom(0.0, 0.0))
    x = _drive(b, 0.0, 5.0)                  # 5 m
    b._map_cb(_grid(free=70, occ=10, unk=20))
    _drive(b, x, 2.0)                        # +2 m
    b._map_cb(_grid(free=80, occ=10, unk=10))
    b._finish()
    paths = [e['path_length_m'] for e in written['coverage_timeline']]
    assert paths == [0.0, 5.0, 7.0]
    assert paths == sorted(paths)                       # cumulative, never decreasing
    assert written['path_length_m'] == 7.0              # final total unchanged


def test_missing_distance_is_null_not_a_crash(monkeypatch):
    b, written = _bench(monkeypatch)
    b._map_cb(_grid())
    b._sample_path_m = []                                # simulate a sample with no recorded distance
    b._finish()
    assert written['coverage_timeline'][0]['path_length_m'] is None
