"""Shared scenario and result schema (scenario/1, result/1) for the simulation benchmarks. Pure Python plus PyYAML.

A scenario file says what is run and what counts as a pass. A result file says what happened in one trial:
valid or invalid, ground-truth contacts judged by commanded motion, the outcome, and the evidence behind it.
`validate_*` return a list of problems (empty = fine). Converters turn the older crossing result rows into result/1.
"""
import math

SCENARIO_SCHEMA, RESULT_SCHEMA = 'scenario/1', 'result/1'
OUTCOMES = ('pass', 'fail', 'invalid')
CONTACT_TRUTH = ('ground_truth',)
CONTACT_JUDGED = ('commanded_motion', 'measured_motion')


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _pose(d, where, keys, probs):
    if not isinstance(d, dict):
        probs.append(f'{where}: must be a mapping')
        return
    for k in keys:
        if not _num(d.get(k)):
            probs.append(f'{where}.{k}: number required')


def validate_scenario(s):
    probs = []
    if not isinstance(s, dict):
        return ['scenario: must be a mapping']
    if s.get('schema') != SCENARIO_SCHEMA:
        probs.append(f'schema: must be {SCENARIO_SCHEMA!r}')
    for k in ('name', 'world'):
        if not isinstance(s.get(k), str) or not s.get(k):
            probs.append(f'{k}: non-empty string required')
    _pose(s.get('spawn'), 'spawn', ('x', 'y', 'yaw'), probs)
    _pose(s.get('goal'), 'goal', ('x', 'y'), probs)
    if not (_num(s.get('timeout_s')) and s['timeout_s'] > 0):
        probs.append('timeout_s: positive number required')
    if not ('trial' in s or 'obstacles' in s):
        probs.append('need a `trial` generator or an `obstacles` list')
    if 'trial' in s and not (isinstance(s['trial'], dict) and s['trial'].get('generator')):
        probs.append('trial.generator: required')
    for i, o in enumerate(s.get('obstacles') or []):
        for k in ('at', 'for', 'x', 'y'):
            if not _num(o.get(k)):
                probs.append(f'obstacles[{i}].{k}: number required')
        if not o.get('kind'):
            probs.append(f'obstacles[{i}].kind: required')
    c = s.get('contact', {})
    if c:
        if c.get('truth') not in CONTACT_TRUTH:
            probs.append(f'contact.truth: one of {CONTACT_TRUTH}')
        if c.get('judged_by') not in CONTACT_JUDGED:
            probs.append(f'contact.judged_by: one of {CONTACT_JUDGED}')
    rule = s.get('pass_rule')
    if not isinstance(rule, dict) or not rule:
        probs.append('pass_rule: non-empty mapping required')
    else:
        if 'reach_goal_within_s' in rule and not _num(rule['reach_goal_within_s']):
            probs.append('pass_rule.reach_goal_within_s: number')
        if 'max_moving_contacts' in rule and not (isinstance(rule['max_moving_contacts'], int) and rule['max_moving_contacts'] >= 0):
            probs.append('pass_rule.max_moving_contacts: integer >= 0')
        d = rule.get('doctor')
        if d is not None and not (isinstance(d, dict) and d.get('detect_any') and _num(d.get('within_s'))):
            probs.append('pass_rule.doctor: needs detect_any and within_s')
    return probs


def validate_result(r):
    probs = []
    if not isinstance(r, dict):
        return ['result: must be a mapping']
    if r.get('schema') != RESULT_SCHEMA:
        probs.append(f'schema: must be {RESULT_SCHEMA!r}')
    if not isinstance(r.get('scenario'), str) or not r.get('scenario'):
        probs.append('scenario: non-empty string required')
    if not isinstance(r.get('seed'), int) or isinstance(r.get('seed'), bool):
        probs.append('seed: integer required')
    if not isinstance(r.get('valid'), bool):
        probs.append('valid: boolean required')
    if r.get('outcome') not in OUTCOMES:
        probs.append(f'outcome: one of {OUTCOMES}')
    if r.get('valid') is False:
        if r.get('outcome') != 'invalid':
            probs.append('an invalid trial must have outcome invalid')
        if not r.get('invalid_reason'):
            probs.append('invalid_reason: required when valid is false')
    elif r.get('valid') is True and r.get('outcome') == 'invalid':
        probs.append('a valid trial cannot have outcome invalid')
    ct = r.get('contact')
    if not isinstance(ct, dict):
        probs.append('contact: mapping required')
    else:
        if ct.get('truth') not in CONTACT_TRUTH:
            probs.append(f'contact.truth: one of {CONTACT_TRUTH}')
        if ct.get('judged_by') not in CONTACT_JUDGED:
            probs.append(f'contact.judged_by: one of {CONTACT_JUDGED}')
        for k in ('contacts', 'moving_contacts'):
            if not (isinstance(ct.get(k), int) and ct[k] >= 0):
                probs.append(f'contact.{k}: integer >= 0')
        if isinstance(ct.get('contacts'), int) and isinstance(ct.get('moving_contacts'), int) \
                and ct['moving_contacts'] > ct['contacts']:
            probs.append('contact.moving_contacts cannot exceed contacts')
        if ct.get('min_clearance_m') is not None and not _num(ct['min_clearance_m']):
            probs.append('contact.min_clearance_m: number or null')
    if not isinstance(r.get('evidence'), dict):
        probs.append('evidence: mapping required')
    k = r.get('kpis')                       # optional; result files written before the KPIs existed have none
    if k is not None:
        if not isinstance(k, dict):
            probs.append('kpis: mapping')
        else:
            for key, v in k.items():
                if key not in KPI_KEYS:
                    probs.append(f'kpis.{key}: unknown KPI')
                elif key == 'personal_space_violated':
                    if v is not None and not isinstance(v, bool):
                        probs.append('kpis.personal_space_violated: boolean or null')
                elif v is not None and not _num(v):
                    probs.append(f'kpis.{key}: number or null')
                elif v is not None and key.endswith('_s') and v < 0:
                    probs.append(f'kpis.{key}: must be >= 0')
    return probs


PERSONAL_SPACE_M = 0.5   # footprint-to-person gap under this counts as inside personal space (Arena private zone, THRI PSC)
KPI_KEYS = ('min_distance_m', 'min_clearance_m', 'personal_space_violated', 'time_in_personal_space_s',
            'time_to_goal_s', 'frozen_s', 'frozen_fraction', 'goal_error_m')


def wilson(k, n, z=1.96):
    """Wilson score interval (low, high) for k successes in n trials; (None, None) when n is 0."""
    if n <= 0:
        return (None, None)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def kpis_from_crossing(row, personal_space_m=PERSONAL_SPACE_M):
    """Social-nav KPIs for one crossing row. Everything is derived from fields the old rows already hold;
    time_in_personal_space_s is the row's `personal_space_s` when the scorer recorded it, else None (no trajectory
    was stored, so it cannot be rescored)."""
    t = row.get('time_s')
    frozen = row.get('frozen_s')
    mc = row.get('min_clearance_m')
    cl = row.get('closest') or {}
    dist = None
    if cl.get('robot') and cl.get('mover'):
        dist = round(math.hypot(cl['robot'][0] - cl['mover'][0], cl['robot'][1] - cl['mover'][1]), 3)
    return {'min_distance_m': dist, 'min_clearance_m': mc,
            'personal_space_violated': None if mc is None else mc < personal_space_m,
            'time_in_personal_space_s': row.get('personal_space_s'),
            'time_to_goal_s': t, 'frozen_s': frozen,
            'frozen_fraction': round(frozen / t, 3) if frozen is not None and t else None,
            'goal_error_m': row.get('goal_error_m')}


def _outcome(valid, passed):
    return 'invalid' if not valid else 'pass' if passed else 'fail'


def result_from_crossing(row, scenario=None):
    """Old crossing_scenario.py JSON row -> result/1. `success` keeps its meaning (reached and no moving contact)."""
    valid = bool(row.get('valid', True))
    evidence = {k: row[k] for k in ('arm', 'nav_status', 'time_s', 'reached', 'frozen_s', 'goal_error_m', 'closest',
                                    'interaction', 'start', 'heading', 'speed', 'travel', 'goal') if k in row}
    return {'schema': RESULT_SCHEMA, 'scenario': scenario or row['kind'], 'seed': int(row['seed']), 'valid': valid,
            'invalid_reason': row.get('invalid_reason') if not valid else None,
            'contact': {'truth': 'ground_truth', 'judged_by': 'commanded_motion', 'contacts': row['contacts'],
                        'moving_contacts': row['moving_contacts'], 'min_clearance_m': row.get('min_clearance_m')},
            'outcome': _outcome(valid, bool(row.get('success'))), 'evidence': evidence,
            'kpis': kpis_from_crossing(row)}


def result_from_blocked(seed, verdict, goal_error_m, control_codes, scenario='blocked_corridor', goal_tolerance=0.5,
                        invalid_reason=None):
    """blocked_corridor run -> result/1. verdict = nav2_fault_inject evaluate() output for the fault run;
    control_codes = codes the doctor raised in the control run (must be empty)."""
    valid = invalid_reason is None
    passed = bool(verdict.get('passed')) and not control_codes and goal_error_m is not None and goal_error_m <= goal_tolerance
    return {'schema': RESULT_SCHEMA, 'scenario': scenario, 'seed': int(seed), 'valid': valid,
            'invalid_reason': invalid_reason,
            'contact': {'truth': 'ground_truth', 'judged_by': 'commanded_motion', 'contacts': 0,
                        'moving_contacts': 0, 'min_clearance_m': None},
            'outcome': _outcome(valid, passed),
            'evidence': {'checks': verdict.get('checks', []), 'control_codes': sorted(control_codes),
                         'goal_error_m': goal_error_m}}


def load_scenario(path):
    import yaml
    with open(path) as f:
        s = yaml.safe_load(f)
    probs = validate_scenario(s)
    if probs:
        raise ValueError(f'{path}: ' + '; '.join(probs))
    return s


def main(argv=None):
    """python3 scenario_schema.py FILE...  -- validates scenario YAMLs (schema scenario/1) or result JSONs (result/1)."""
    import json
    import sys
    import yaml
    bad = 0
    for p in (argv if argv is not None else sys.argv[1:]):
        with open(p) as f:
            d = yaml.safe_load(f)
        probs = validate_result(d) if isinstance(d, dict) and d.get('schema') == RESULT_SCHEMA else validate_scenario(d)
        print(p, 'ok' if not probs else json.dumps(probs))
        bad += bool(probs)
    return 1 if bad else 0


if __name__ == '__main__':
    raise SystemExit(main())
