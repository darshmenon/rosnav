"""Shared scenario/result schema: validator, shipped scenario files, converters; pass rules unchanged."""
import copy
import glob
import json
import os
import sys

import pytest
import yaml

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import crossing_core as core  # noqa: E402
import scenario_schema as ss  # noqa: E402

SCEN = os.path.join(HERE, '..', 'scenarios')
FILES = sorted(glob.glob(os.path.join(SCEN, '*.yaml')))


def _load(n):
    return ss.load_scenario(os.path.join(SCEN, n + '.yaml'))


def test_three_scenarios_ship_and_validate():
    assert {os.path.basename(f)[:-5] for f in FILES} >= {'crossing', 'head_on', 'blocked_corridor'}
    for f in FILES:
        assert ss.validate_scenario(yaml.safe_load(open(f))) == [], f


@pytest.mark.parametrize('kind', core.KINDS)
def test_crossing_files_keep_the_original_pass_rule_and_trial_args(kind):
    s = _load(kind)
    assert s['trial']['kind'] == kind and s['name'] == kind
    assert s['pass_rule'] == {'reach_goal_within_s': 60, 'max_moving_contacts': 0}
    assert s['contact']['merge_gap_s'] == core.CONTACT_GAP_S
    assert s['goal']['tolerance_m'] == 0.35 and s['trial']['goal_distance'] == 5.0 and s['trial']['robot_speed'] == 0.3
    assert s['validity']['start_tolerance_m'] == 0.4


def test_blocked_corridor_file_keeps_the_pass_rule():
    s = _load('blocked_corridor')
    d = s['pass_rule']['doctor']
    assert d == {'detect_any': ['NO_PROGRESS', 'LOG_NO_PROGRESS', 'CMD_ZERO', 'RECOVERY_LOOP', 'LOG_PLAN_FAILED'],
                 'within_s': 25, 'clear_within_s': 40, 'forbid': ['TF_FREEZE', 'TF_EDGE_STALE', 'SCAN_STALE']}
    assert s['pass_rule']['reach_goal_within_s'] == 90 and s['goal']['tolerance_m'] == 0.5
    assert s['pass_rule']['control_run_flags_none'] is True
    o, = s['obstacles']
    assert (o['at'], o['for'], o['kind'], o['x'], o['y'], o['size'], o['width']) == (5, 15, 'block', -0.5, 0.0, 0.4, 9.6)


@pytest.mark.parametrize('mut,frag', [
    (lambda s: s.pop('world'), 'world'),
    (lambda s: s.update(schema='scenario/9'), 'schema'),
    (lambda s: s['goal'].pop('x'), 'goal.x'),
    (lambda s: s.update(timeout_s=0), 'timeout_s'),
    (lambda s: s.pop('trial'), 'trial'),
    (lambda s: s.update(pass_rule={}), 'pass_rule'),
    (lambda s: s['contact'].update(judged_by='guess'), 'judged_by'),
    (lambda s: s['pass_rule'].update(max_moving_contacts=-1), 'max_moving_contacts'),
])
def test_scenario_validator_rejects(mut, frag):
    s = copy.deepcopy(_load('crossing'))
    mut(s)
    assert any(frag in p for p in ss.validate_scenario(s))


def test_blocked_obstacle_needs_numbers_and_kind():
    s = copy.deepcopy(_load('blocked_corridor'))
    s['obstacles'][0].pop('at')
    s['obstacles'][0].pop('kind')
    probs = ss.validate_scenario(s)
    assert any('obstacles[0].at' in p for p in probs) and any('kind' in p for p in probs)


def _row(**kw):
    r = dict(arm='dwb', kind='crossing', seed=2, start=[2.5, 3.4], heading=-1.57, speed=0.43, travel=6.8, goal=[5.0, 0.0],
             success=False, reached=False, time_s=None, contacts=2, moving_contacts=1, min_clearance_m=-0.015,
             interaction=True, frozen_s=4.0, nav_status=4, valid=True, invalid_reason=None, closest={}, goal_error_m=1.2)
    r.update(kw)
    return r


def test_crossing_row_converts_and_validates():
    r = ss.result_from_crossing(_row())
    assert ss.validate_result(r) == []
    assert r['outcome'] == 'fail' and r['contact']['moving_contacts'] == 1 and r['evidence']['arm'] == 'dwb'
    assert ss.result_from_crossing(_row(success=True, moving_contacts=0, contacts=1))['outcome'] == 'pass'
    assert json.loads(json.dumps(r)) == r


def test_invalid_trial_is_invalid_not_a_failure():
    r = ss.result_from_crossing(_row(valid=False, invalid_reason='start offset 0.9 m', success=False))
    assert r['outcome'] == 'invalid' and r['invalid_reason'] and ss.validate_result(r) == []


@pytest.mark.parametrize('mut,frag', [
    (lambda r: r.update(outcome='maybe'), 'outcome'),
    (lambda r: r.update(valid=False), 'invalid'),
    (lambda r: r.update(seed='3'), 'seed'),
    (lambda r: r['contact'].update(moving_contacts=5), 'moving_contacts'),
    (lambda r: r['contact'].update(truth='tf'), 'truth'),
    (lambda r: r.update(evidence=None), 'evidence'),
    (lambda r: r.pop('scenario'), 'scenario'),
])
def test_result_validator_rejects(mut, frag):
    r = ss.result_from_crossing(_row())
    mut(r)
    assert any(frag in p for p in ss.validate_result(r))


def test_valid_trial_cannot_be_called_invalid():
    r = ss.result_from_crossing(_row())
    r['outcome'] = 'invalid'
    assert ss.validate_result(r)


def test_blocked_result_pass_rule():
    ok = {'passed': True, 'checks': [{'name': 'detect any', 'ok': True}]}
    assert ss.result_from_blocked(0, ok, 0.3, [])['outcome'] == 'pass'
    assert ss.result_from_blocked(0, ok, 0.8, [])['outcome'] == 'fail'            # goal missed
    assert ss.result_from_blocked(0, ok, 0.3, ['CMD_ZERO'])['outcome'] == 'fail'  # control run raised a code
    assert ss.result_from_blocked(0, {'passed': False}, 0.3, [])['outcome'] == 'fail'
    assert ss.result_from_blocked(0, ok, None, [])['outcome'] == 'fail'
    bad = ss.result_from_blocked(0, ok, 0.3, [], invalid_reason='Nav2 not active')
    assert bad['outcome'] == 'invalid' and ss.validate_result(bad) == []


def test_cli_validates_files(tmp_path):
    good = tmp_path / 'r.json'
    good.write_text(json.dumps(ss.result_from_crossing(_row())))
    bad = tmp_path / 'b.json'
    bad.write_text(json.dumps({'schema': 'result/1'}))
    assert ss.main([str(good)] + FILES) == 0
    assert ss.main([str(bad)]) == 1


def test_wilson_interval_known_values():
    lo, hi = ss.wilson(9, 11)
    assert (round(lo, 2), round(hi, 2)) == (0.52, 0.95)
    assert ss.wilson(0, 12)[0] == 0.0 and round(ss.wilson(0, 12)[1], 2) == 0.24
    assert ss.wilson(5, 5)[1] == 1.0 and ss.wilson(0, 0) == (None, None)


def test_crossing_result_carries_kpis():
    r = ss.result_from_crossing(_row(time_s=16.4, frozen_s=1.6, min_clearance_m=0.39,
                                     closest={'robot': [2.0, 0.0, 0.0], 'mover': [2.0, 0.6], 't': 3.0}))
    k = r['kpis']
    assert ss.validate_result(r) == []
    assert k['min_distance_m'] == 0.6 and k['personal_space_violated'] is True
    assert k['frozen_fraction'] == 0.098 and k['time_in_personal_space_s'] is None
    far = ss.result_from_crossing(_row(min_clearance_m=0.8))
    assert far['kpis']['personal_space_violated'] is False
    assert ss.result_from_crossing(_row(time_s=None))['kpis']['frozen_fraction'] is None


def test_kpi_validation_and_old_results_without_kpis():
    r = ss.result_from_crossing(_row())
    r['kpis']['bogus'] = 1
    r['kpis']['time_to_goal_s'] = 'x'
    probs = ss.validate_result(r)
    assert any('bogus' in p for p in probs) and any('time_to_goal_s' in p for p in probs)
    r2 = ss.result_from_crossing(_row())
    del r2['kpis']
    assert ss.validate_result(r2) == []


def test_rescore_table_counts_invalid_apart(tmp_path):
    sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
    import rescore_crossing as rc
    rows = [_row(seed=i, success=i < 2, moving_contacts=0 if i < 2 else 1, contacts=1) for i in range(4)]
    rows.append(_row(seed=9, valid=False, invalid_reason='x'))
    for r in rows:
        (tmp_path / f"dwb_crossing_s{r['seed']}.json").write_text(json.dumps(r))
    (tmp_path / 'map_crossing.json').write_text('{}')
    res = rc.rescore(rc.load_rows(str(tmp_path)))
    assert len(res) == 5
    line = [ln for ln in rc.table(res).splitlines() if ln.startswith('| dwb')][0]
    assert '| 4 | 1 | 2/4 [0.15, 0.85] |' in line
