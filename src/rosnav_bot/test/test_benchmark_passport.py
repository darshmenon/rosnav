"""Benchmark passport card + diff (stdlib only)."""
import copy
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import benchmark_passport as bp  # noqa: E402


def card(tmp_path, world_text='w', load=0.5):
    w = tmp_path / 'w.sdf'
    w.write_text(world_text)
    p = tmp_path / 'p.yaml'
    p.write_text('x: 1')
    c = bp.build_card(str(p), str(w), seed=1, launch='ros2 launch x', metrics={'cov': 0.9}, cwd=str(tmp_path))
    c['host']['load1'] = load
    c['host']['cpu_count'] = 8
    return c


def test_card_fields_and_missing_git(tmp_path):
    c = card(tmp_path)
    assert len(c['world_sha256']) == 64 and len(c['params_sha256']) == 64
    assert c['git'] == {'commit': None, 'dirty': None}      # tmp_path is not a repo
    assert c['seed'] == 1 and c['python'] and c['metrics'] == {'cov': 0.9}


def test_missing_files_are_none():
    assert bp.sha256_file('/nonexistent/x') is None
    assert bp.sha256_file(None) is None


def test_git_missing_binary(monkeypatch, tmp_path):
    monkeypatch.setenv('PATH', '')
    assert bp.git_info(str(tmp_path))['commit'] is None


def test_diff_identical_comparable(tmp_path):
    a = card(tmp_path)
    r = bp.diff_cards(a, copy.deepcopy(a))
    assert r['comparable'] and not r['changes'] and not r['metric_changes']


def test_diff_world_change_non_comparable(tmp_path):
    a = card(tmp_path)
    b = card(tmp_path, world_text='other')
    b['metrics']['cov'] = 0.5
    r = bp.diff_cards(a, b)
    assert not r['comparable']
    assert any(c['field'] == 'world_sha256' for c in r['changes'])
    assert r['metric_changes'][0]['metric'] == 'cov'


def test_diff_heavy_load(tmp_path):
    a, b = card(tmp_path, load=0.4), card(tmp_path, load=12.0)
    r = bp.diff_cards(a, b)
    assert not r['comparable'] and any('load' in w for w in r['warnings'])
    assert bp.diff_cards(card(tmp_path, load=0.4), card(tmp_path, load=0.6))['comparable']


def test_cli_roundtrip(tmp_path, capsys):
    w = tmp_path / 'w.sdf'
    w.write_text('a')
    a, b = tmp_path / 'a.json', tmp_path / 'b.json'
    for out in (a, b):
        assert bp.main(['make', '--out', str(out), '--world', str(w), '--metric', 'k=1.5',
                        '--repo', str(tmp_path)]) == 0
    assert json.load(open(a))['metrics'] == {'k': 1.5}
    assert bp.main(['diff', str(a), str(b)]) in (0, 1)
    assert bp.main(['diff', str(a), str(tmp_path / 'nope.json')]) == 2


def _bench_module():
    import importlib
    return importlib.import_module('benchmark')


class _Log:
    def info(self, *a):
        pass

    def warning(self, *a):
        pass


def test_write_report_passport_off_writes_nothing(tmp_path, monkeypatch):
    monkeypatch.delenv('PASSPORT', raising=False)
    b = _bench_module()
    b._PASSPORT.clear()
    b._write_report(str(tmp_path), 'l', 'slam', {'coverage': 0.9}, _Log())
    assert sorted(p.name for p in tmp_path.iterdir()) == ['l_slam.json']


def test_write_report_passport_on_writes_card(tmp_path, monkeypatch):
    monkeypatch.delenv('PASSPORT', raising=False)
    b = _bench_module()
    w = tmp_path / 'w.sdf'
    w.write_text('w')
    b._PASSPORT.clear()
    b._PASSPORT.update(enabled=True, world=str(w), seed=4, launch='ros2 launch x', params='')
    try:
        b._write_report(str(tmp_path), 'l', 'slam', {'coverage': 0.9, 'note': 'x', 'ok': True}, _Log())
    finally:
        b._PASSPORT.clear()
    c = json.load(open(tmp_path / 'l_slam.passport.json'))
    assert c['metrics']['coverage'] == 0.9 and 'note' not in c['metrics'] and 'ok' not in c['metrics']
    assert c['seed'] == 4 and len(c['world_sha256']) == 64 and c['launch_command'] == 'ros2 launch x'
    assert c['params_sha256'] is None


def test_write_card_missing_git_null(tmp_path):
    out = tmp_path / 'c.json'
    bp.write_card(str(out), metrics={'a': 1}, cwd=str(tmp_path))
    c = json.load(open(out))
    assert c['git'] == {'commit': None, 'dirty': None} and c['metrics'] == {'a': 1}
