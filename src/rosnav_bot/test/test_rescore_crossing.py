"""rescore_crossing: row loading, median and Wilson helpers, table, CLI exit codes."""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import rescore_crossing as rc  # noqa: E402


def row(**kw):
    r = dict(arm='dwb', kind='crossing', seed=1, start=[2.5, 3.4], heading=-1.57, speed=0.43,
             travel=6.8, goal=[5.0, 0.0], success=True, reached=True, time_s=10.0, contacts=0,
             moving_contacts=0, min_clearance_m=0.8, interaction=True, frozen_s=1.0, nav_status=4,
             valid=True, invalid_reason=None, closest={}, goal_error_m=0.1)
    r.update(kw)
    return r


def write_rows(d, rows):
    for r in rows:
        (d / f"{r['arm']}_{r['kind']}_s{r['seed']}.json").write_text(json.dumps(r))


def test_median_odd_even_and_empty():
    assert rc._median([]) is None
    assert rc._median([3, 1, 2]) == 2
    assert rc._median([4, 1, 3, 2]) == 2.5


def test_ci_formats_counts_and_interval():
    assert rc._ci(0, 0) == '-'
    text = rc._ci(2, 4)
    assert text.startswith('2/4 [') and text.endswith(']')


def test_load_rows_skips_non_row_files(tmp_path):
    write_rows(tmp_path, [row(seed=1), row(seed=2)])
    (tmp_path / 'summary_s3.json').write_text(json.dumps({'note': 'no arm/kind/seed'}))
    (tmp_path / 'list_s4.json').write_text('[1, 2]')
    (tmp_path / 'dwb_crossing.json').write_text(json.dumps(row()))  # no _s<seed> suffix
    rows = rc.load_rows(str(tmp_path))
    assert [r['seed'] for r in rows] == [1, 2]


def test_load_rows_empty_dir(tmp_path):
    assert rc.load_rows(str(tmp_path)) == []


def test_table_groups_by_arm_and_scenario(tmp_path):
    write_rows(tmp_path, [row(arm='dwb', seed=1), row(arm='mppi', seed=1),
                          row(arm='mppi', kind='head_on', seed=1)])
    text = rc.table(rc.rescore(rc.load_rows(str(tmp_path))))
    lines = text.splitlines()
    assert len(lines) == 2 + 3
    assert any(ln.startswith('| dwb | crossing |') for ln in lines)
    assert any(ln.startswith('| mppi | head_on |') for ln in lines)


def test_table_all_invalid_group_prints_dashes(tmp_path):
    write_rows(tmp_path, [row(seed=1, valid=False, invalid_reason='x'),
                          row(seed=2, valid=False, invalid_reason='x')])
    line = rc.table(rc.rescore(rc.load_rows(str(tmp_path)))).splitlines()[-1]
    assert line.startswith('| dwb | crossing | 0 | 2 | - |')


def test_table_median_time_and_missing_time(tmp_path):
    write_rows(tmp_path, [row(seed=1, time_s=10.0), row(seed=2, time_s=20.0),
                          row(seed=3, success=False, time_s=None)])
    line = rc.table(rc.rescore(rc.load_rows(str(tmp_path)))).splitlines()[-1]
    assert ' 15.0 |' in line


def test_main_usage_error_without_dir(capsys):
    assert rc.main([]) == 2
    assert 'rescore_crossing.py DIR' in capsys.readouterr().out


def test_main_prints_table_and_writes_json(tmp_path, capsys):
    write_rows(tmp_path, [row(seed=1), row(seed=2)])
    out = tmp_path / 'out.json'
    assert rc.main([str(tmp_path), '--out-json', str(out)]) == 0
    assert '| Arm | Scenario |' in capsys.readouterr().out
    data = json.loads(out.read_text())
    assert [r['seed'] for r in data] == [1, 2]


def test_main_reports_invalid_results(tmp_path, capsys, monkeypatch):
    write_rows(tmp_path, [row(seed=1)])
    monkeypatch.setattr(rc.ss, 'validate_result', lambda r: ['kpis.bogus: unknown KPI'])
    assert rc.main([str(tmp_path)]) == 1
    out = capsys.readouterr().out
    assert 'invalid results' in out and 'kpis.bogus' in out
    assert '| Arm |' not in out
