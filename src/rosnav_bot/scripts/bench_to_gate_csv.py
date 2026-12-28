#!/usr/bin/env python3
"""Turn a rosnav nav benchmark report into a seed,success,status CSV.

A run's own "seed" field (from a goals file with a `seeds:` list) is used when present,
otherwise goal_index. A goal that hit goal_timeout_sec is a failure (status ok); trials never
attempted because Nav2 was down are status invalid. --seeds-file FILE (integers, whitespace
separated) pins the expected seed set: any missing or extra seed is refused.

A JSON list of crossing `result/1` rows (reports/crossing_v2_rescored_result1.json) is read too; pick
one arm and scenario with --arm and --kind (collisions = all contacts there). --with-frozen adds `frozen_s`.
--with-spl adds an `spl` column (extra column, ignored by the gate), see spl_of().

Input is an existing <label>_nav.json written by benchmark.py (mode nav). Each
entry in "runs" becomes one row: seed = goal_index, success = 1 or 0, status =
"ok" or "invalid" (benchmark.py marks mislocalised starts invalid; robot-eval-gate
counts those as INVALID, not as failures). Reads files only, runs no simulation.

    bench_to_gate_csv.py cafe_dwb_nav.json -o cafe_dwb.csv

Several reports (repeat runs of the same goals) reuse the same goal_index, and
robot-eval-gate calls duplicate seeds INVALID. So with more than one report the
script refuses when seeds repeat, unless --run-offset N is given: then the
seed becomes position_of_report * N + goal_index (N must exceed the goal
count). Keep the report order the same for candidate and baseline so seeds pair.
"""
import argparse
import csv
import json
import sys


def spl_of(run):
    """Success weighted by path length: S * L / max(P, L), or None if it cannot be computed.

    P = the robot's travelled path (ground-truth path if recorded, else odometry). L = the
    planner's path length for the trial, else the straight-line distance (a lower bound on
    the true shortest path, so SPL is then pessimistic). None for invalid trials.
    """
    if run.get('invalid'):
        return None
    shortest = run.get('planned_path_len_m') or run.get('straight_line_m')
    travelled = run.get('gt_path_len_m') or run.get('actual_path_len_m')
    if not shortest or not travelled:
        return None
    if not run.get('success'):
        return 0.0
    return round(min(1.0, shortest / max(travelled, shortest)), 3)


def frozen_s_of(run, step_s=0.5, min_move_m=0.015):
    """Seconds the robot stood still. A crossing result carries it as `frozen_s`. For a nav report it is
    counted from `track` (one sample per 0.5 s, [t, map_xy, gt_xy, odom_xy]): each step whose ground-truth
    (else map) displacement is under 1.5 cm, i.e. under 0.03 m/s, counts 0.5 s. None if neither exists."""
    if run.get('frozen_s') is not None:
        return run['frozen_s']
    track = run.get('track') or []
    if len(track) < 2:
        return None
    still = 0
    for a, b in zip(track, track[1:]):
        pa, pb = (a[2] or a[1]), (b[2] or b[1])
        if pa and pb and ((pb[0] - pa[0]) ** 2 + (pb[1] - pa[1]) ** 2) ** 0.5 < min_move_m:
            still += 1
    return round(still * step_s, 1)


def _crossing_runs(report, arm=None, kind=None):
    """Normalise crossing `result/1` rows (a JSON list) to the fields this tool reads."""
    runs = []
    for r in report:
        if not isinstance(r, dict) or r.get('schema') != 'result/1':
            raise ValueError('a JSON list must hold result/1 crossing results')
        if (arm and r.get('evidence', {}).get('arm') != arm) or (kind and r.get('scenario') != kind):
            continue
        runs.append({'seed': r['seed'], 'success': r.get('outcome') == 'pass', 'invalid': not r.get('valid', True),
                     'frozen_s': (r.get('kpis') or {}).get('frozen_s'),
                     'collisions': None if not r.get('valid', True) else (r.get('contact') or {}).get('contacts')})
    if not runs:
        raise ValueError('no crossing results match --arm/--kind')
    return runs


def rows_from_report(report, with_spl=False, with_collisions=False, with_frozen=False, arm=None, kind=None):
    if isinstance(report, list):
        runs = _crossing_runs(report, arm, kind)
    else:
        runs = report.get('runs')
        if not isinstance(runs, list):
            raise ValueError('no "runs" list: not a benchmark.py nav report')
    rows = []
    for i, r in enumerate(runs):
        invalid = bool(r.get('invalid'))
        ok = bool(r.get('success')) and not invalid
        rows.append({'seed': r.get('seed', r.get('goal_index', i)),
                     'success': 1 if ok else 0,
                     'status': 'invalid' if invalid else 'ok'})
        if with_collisions:
            n = r.get('collisions')
            rows[-1]['collisions'] = '' if n is None else n
        if with_frozen:
            f = frozen_s_of(r)
            rows[-1]['frozen_s'] = '' if f is None else f
        if with_spl:
            v = spl_of(r)
            rows[-1]['spl'] = '' if v is None else v
    return rows


def combine(reports, run_offset=None, with_spl=False, with_collisions=False, with_frozen=False, arm=None, kind=None):
    """Rows from one or more reports, with unique integer seeds or ValueError."""
    rows = []
    for k, rep in enumerate(reports):
        part = rows_from_report(rep, with_spl, with_collisions, with_frozen, arm, kind)
        if run_offset:
            if any(int(r['seed']) >= run_offset for r in part):
                raise ValueError('--run-offset %d is not larger than every goal_index' % run_offset)
            for r in part:
                r['seed'] = k * run_offset + int(r['seed'])
        rows.extend(part)
    seeds = [r['seed'] for r in rows]
    dup = sorted({x for x in seeds if seeds.count(x) > 1})
    if dup:
        raise ValueError('duplicate seeds %s (repeat runs of the same goals); '
                         'pass --run-offset N to make them unique' % dup[:5])
    return rows


def check_pinned(rows, path):
    """ValueError unless the CSV's seeds are exactly the ones in the pinned file."""
    with open(path) as f:
        pinned = {int(x) for x in f.read().split()}
    got = {int(r['seed']) for r in rows}
    if got != pinned:
        raise ValueError('seeds differ from %s: missing %s, extra %s'
                         % (path, sorted(pinned - got)[:5], sorted(got - pinned)[:5]))


def write_csv(rows, out):
    cols = ['seed', 'success', 'status'] + (['collisions'] if rows and 'collisions' in rows[0] else []) \
        + (['frozen_s'] if rows and 'frozen_s' in rows[0] else []) \
        + (['spl'] if rows and 'spl' in rows[0] else [])
    w = csv.DictWriter(out, fieldnames=cols)
    w.writeheader()
    w.writerows(rows)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('report', nargs='+', help='benchmark.py nav report(s) (.json)')
    ap.add_argument('--with-spl', action='store_true',
                    help='add an spl column (success weighted by path length); off by default')
    ap.add_argument('--with-collisions', action='store_true',
                    help='add a collisions column (count per goal; empty if not recorded)')
    ap.add_argument('--with-frozen', action='store_true',
                    help='add a frozen_s column: seconds standing still (empty if unknown); off by default')
    ap.add_argument('--arm', help='crossing results only: keep this arm')
    ap.add_argument('--kind', help='crossing results only: keep crossing or head_on')
    ap.add_argument('--seeds-file', help='pinned seed list; refuse if the seeds differ')
    ap.add_argument('--run-offset', type=int, help='seed = report_position * N + goal_index')
    ap.add_argument('-o', '--out', help='output CSV (default: stdout)')
    args = ap.parse_args(argv)
    try:
        reports = []
        for path in args.report:
            with open(path) as f:
                reports.append(json.load(f))
        rows = combine(reports, args.run_offset, args.with_spl, args.with_collisions,
                       args.with_frozen, args.arm, args.kind)
        if args.seeds_file:
            check_pinned(rows, args.seeds_file)
    except (OSError, ValueError) as e:
        print(f'error: {e}', file=sys.stderr)
        return 3
    if args.out:
        with open(args.out, 'w', newline='') as f:
            write_csv(rows, f)
    else:
        write_csv(rows, sys.stdout)
    return 0


if __name__ == '__main__':
    sys.exit(main())
