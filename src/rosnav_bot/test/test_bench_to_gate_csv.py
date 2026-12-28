"""bench_to_gate_csv on a fake nav report; no ROS or simulator."""
import csv
import importlib.util
import json
from pathlib import Path

_S = Path(__file__).resolve().parents[1] / 'scripts' / 'bench_to_gate_csv.py'
_spec = importlib.util.spec_from_file_location('bench_to_gate_csv', _S)
tool = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tool)


def test_rows_and_invalid(tmp_path):
    rep = {'runs': [
        {'goal_index': 0, 'success': True},
        {'goal_index': 1, 'success': False},
        {'goal_index': 2, 'success': False, 'invalid': True},
    ]}
    src, out = tmp_path / 'r_nav.json', tmp_path / 'o.csv'
    src.write_text(json.dumps(rep))
    assert tool.main([str(src), '-o', str(out)]) == 0
    rows = list(csv.DictReader(out.open()))
    assert [(r['seed'], r['success'], r['status']) for r in rows] == [
        ('0', '1', 'ok'), ('1', '0', 'ok'), ('2', '0', 'invalid')]


def test_bad_input_exits_3(tmp_path):
    src = tmp_path / 'x.json'
    src.write_text('{"mode": "slam"}')
    assert tool.main([str(src)]) == 3


def _two(tmp_path):
    rep = {'runs': [{'goal_index': 0, 'success': True}, {'goal_index': 1, 'success': False}]}
    a, b = tmp_path / 'a.json', tmp_path / 'b.json'
    a.write_text(json.dumps(rep))
    b.write_text(json.dumps(rep))
    return str(a), str(b)


def test_repeat_runs_refused_without_offset(tmp_path):
    a, b = _two(tmp_path)
    assert tool.main([a, b]) == 3


def test_repeat_runs_get_unique_seeds_with_offset(tmp_path):
    a, b = _two(tmp_path)
    out = tmp_path / 'o.csv'
    assert tool.main([a, b, '--run-offset', '100', '-o', str(out)]) == 0
    seeds = [r['seed'] for r in csv.DictReader(out.open())]
    assert seeds == ['0', '1', '100', '101']
    assert tool.main([a, b, '--run-offset', '1']) == 3


def test_run_seed_field_used_over_goal_index():
    rows = tool.rows_from_report({'runs': [
        {'goal_index': 0, 'seed': 7001, 'success': True},
        {'goal_index': 1, 'seed': 7002, 'success': False, 'timed_out': True}]})
    assert [(r['seed'], r['success'], r['status']) for r in rows] == [
        (7001, 1, 'ok'), (7002, 0, 'ok')]


def test_pinned_seed_file(tmp_path):
    rep = {'runs': [{'goal_index': i, 'success': True} for i in range(3)]}
    src, out, pin = tmp_path / 'r.json', tmp_path / 'o.csv', tmp_path / 'seeds.txt'
    src.write_text(json.dumps(rep))
    pin.write_text('0\n1\n2\n')
    assert tool.main([str(src), '--seeds-file', str(pin), '-o', str(out)]) == 0
    pin.write_text('0 1 2 3')
    assert tool.main([str(src), '--seeds-file', str(pin)]) == 3
    pin.write_text('0 1')
    assert tool.main([str(src), '--seeds-file', str(pin)]) == 3


def test_spl_column_off_by_default_and_computed_when_asked(tmp_path):
    rep = {'runs': [
        {'goal_index': 0, 'success': True, 'planned_path_len_m': 4.0, 'gt_path_len_m': 5.0},
        {'goal_index': 1, 'success': True, 'planned_path_len_m': 4.0, 'gt_path_len_m': 3.0},
        {'goal_index': 2, 'success': False, 'planned_path_len_m': 4.0, 'gt_path_len_m': 9.0},
        {'goal_index': 3, 'success': False, 'invalid': True, 'planned_path_len_m': 4.0},
        {'goal_index': 4, 'success': True, 'straight_line_m': 2.0, 'actual_path_len_m': 2.5},
        {'goal_index': 5, 'success': True}]}
    src, plain, withspl = tmp_path / 'r.json', tmp_path / 'p.csv', tmp_path / 's.csv'
    src.write_text(json.dumps(rep))
    assert tool.main([str(src), '-o', str(plain)]) == 0
    assert list(next(csv.reader(plain.open()))) == ['seed', 'success', 'status']
    assert tool.main([str(src), '--with-spl', '-o', str(withspl)]) == 0
    rows = list(csv.DictReader(withspl.open()))
    assert [r['spl'] for r in rows] == ['0.8', '1.0', '0.0', '', '0.8', '']


def test_collisions_column_and_status_stay_ok(tmp_path):
    rep = {'runs': [
        {'goal_index': 0, 'success': True, 'collisions': 0},
        {'goal_index': 1, 'success': False, 'collisions': 2},
        {'goal_index': 2, 'success': True, 'collisions': None},
        {'goal_index': 3, 'success': False, 'invalid': True, 'collisions': None}]}
    src, out = tmp_path / 'r.json', tmp_path / 'o.csv'
    src.write_text(json.dumps(rep))
    assert tool.main([str(src), '--with-collisions', '-o', str(out)]) == 0
    rows = list(csv.DictReader(out.open()))
    assert [(r['success'], r['status'], r['collisions']) for r in rows] == [
        ('1', 'ok', '0'), ('0', 'ok', '2'), ('1', 'ok', ''), ('0', 'invalid', '')]
    plain = tmp_path / 'p.csv'
    assert tool.main([str(src), '-o', str(plain)]) == 0
    assert 'collisions' not in next(csv.reader(plain.open()))


def _crossing(seed, arm, kind, outcome='pass', valid=True, frozen=1.0, contacts=0):
    return {'schema': 'result/1', 'scenario': kind, 'seed': seed, 'valid': valid, 'outcome': outcome,
            'contact': {'contacts': contacts}, 'evidence': {'arm': arm}, 'kpis': {'frozen_s': frozen}}


def test_crossing_results_filtered_by_arm_and_kind_with_frozen(tmp_path):
    rep = [_crossing(0, 'cv', 'head_on', 'fail', frozen=15.2, contacts=1),
           _crossing(1, 'cv', 'head_on', 'fail', valid=False, frozen=None),
           _crossing(0, 'dwb', 'head_on', 'fail', frozen=3.0),
           _crossing(0, 'cv', 'crossing', 'pass', frozen=0.5)]
    src, out = tmp_path / 'c.json', tmp_path / 'o.csv'
    src.write_text(json.dumps(rep))
    assert tool.main([str(src), '--arm', 'cv', '--kind', 'head_on', '--with-frozen', '--with-collisions',
                      '-o', str(out)]) == 0
    rows = list(csv.DictReader(out.open()))
    assert [(r['seed'], r['success'], r['status'], r['frozen_s'], r['collisions']) for r in rows] == [
        ('0', '0', 'ok', '15.2', '1'), ('1', '0', 'invalid', '', '')]
    assert tool.main([str(src), '--arm', 'nope']) == 3          # nothing matches: refused


def test_frozen_default_off_and_nav_track_counts_still_steps():
    track = [[0.0, None, [0.0, 0.0], None], [0.5, None, [0.0, 0.0], None], [1.0, None, [0.0, 0.0], None],
             [1.5, None, [0.2, 0.0], None]]
    assert tool.frozen_s_of({'track': track}) == 1.0           # two still steps of 0.5 s, then it moves
    assert tool.frozen_s_of({}) is None and tool.frozen_s_of({'frozen_s': 2.5}) == 2.5
    rows = tool.rows_from_report({'runs': [{'goal_index': 0, 'success': True, 'track': track}]})
    assert 'frozen_s' not in rows[0]
