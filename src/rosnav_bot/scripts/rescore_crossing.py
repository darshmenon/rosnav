"""Rescore recorded crossing/head-on trial rows as result/1 with KPIs and Wilson 95% intervals. Offline, pure Python.

  python3 rescore_crossing.py DIR [--out-json FILE]   (DIR holds <arm>_<kind>_s<seed>.json rows)

Rates are over valid trials; invalid trials are counted apart. time_in_personal_space_s is None for old rows (no
trajectory was stored), so the personal-space column is the trial-level flag: closest footprint gap under 0.5 m.
"""
import glob
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scenario_schema as ss  # noqa: E402


def load_rows(d):
    rows = []
    for p in sorted(glob.glob(os.path.join(d, '*_s[0-9]*.json'))):
        with open(p) as f:
            r = json.load(f)
        if isinstance(r, dict) and 'arm' in r and 'kind' in r and 'seed' in r:
            rows.append(r)
    return rows


def rescore(rows):
    """-> list of result/1 dicts, each with arm kept in evidence."""
    return [ss.result_from_crossing(r) for r in rows]


def _ci(k, n):
    lo, hi = ss.wilson(k, n)
    return '-' if lo is None else f'{k}/{n} [{lo:.2f}, {hi:.2f}]'


def _median(v):
    v = sorted(v)
    return None if not v else (v[(len(v) - 1) // 2] + v[len(v) // 2]) / 2


def table(results):
    groups = {}
    for r in results:
        groups.setdefault((r['evidence']['arm'], r['scenario']), []).append(r)
    out = ['| Arm | Scenario | Valid | Invalid | Pass [95% Wilson] | Moving contact | Personal-space violation | Median min distance m | Median time to goal s | Mean frozen fraction |',
           '|---|---|---|---|---|---|---|---|---|---|']
    for (arm, sc), g in sorted(groups.items()):
        v = [r for r in g if r['valid']]
        n = len(v)
        if not n:
            out.append(f'| {arm} | {sc} | 0 | {len(g)} | - | - | - | - | - | - |')
            continue
        k = [r['kpis'] for r in v]
        dist = _median([x['min_distance_m'] for x in k if x['min_distance_m'] is not None])
        ttg = _median([x['time_to_goal_s'] for x in k if x['time_to_goal_s'] is not None])
        ff = [x['frozen_fraction'] for x in k if x['frozen_fraction'] is not None]
        out.append(f"| {arm} | {sc} | {n} | {len(g) - n} | {_ci(sum(r['outcome'] == 'pass' for r in v), n)} | "
                   f"{_ci(sum(r['contact']['moving_contacts'] > 0 for r in v), n)} | "
                   f"{_ci(sum(bool(x['personal_space_violated']) for x in k), n)} | "
                   f"{'-' if dist is None else f'{dist:.2f}'} | {'-' if ttg is None else f'{ttg:.1f}'} | "
                   f"{'-' if not ff else f'{sum(ff) / len(ff):.2f}'} |")
    return '\n'.join(out)


def main(argv=None):
    a = list(argv if argv is not None else sys.argv[1:])
    out_json = a.pop(a.index('--out-json') + 1) if '--out-json' in a else None
    a = [x for x in a if x != '--out-json']
    if len(a) != 1:
        print(__doc__)
        return 2
    results = rescore(load_rows(a[0]))
    bad = [(r['scenario'], r['seed'], p) for r in results for p in ss.validate_result(r)]
    if bad:
        print('invalid results:', bad)
        return 1
    print(table(results))
    if out_json:
        with open(out_json, 'w') as f:
            json.dump(results, f, indent=1)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
