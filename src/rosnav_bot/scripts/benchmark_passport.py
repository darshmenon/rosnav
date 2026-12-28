#!/usr/bin/env python3
"""Benchmark passport: a run card JSON and a diff that flags non-comparable runs. Pure stdlib, no ROS.

  benchmark_passport.py make --out card.json --params p.yaml --world w.sdf --seed 3 \
        --launch "ros2 launch ..." --metric coverage=0.93 --metric time_s=412
  benchmark_passport.py diff a.json b.json      # exit 1 if runs are not comparable
Missing git / ROS / files degrade to null with a logged warning.
"""
import argparse
import hashlib
import json
import logging
import os
import platform
import subprocess
import sys
import time

log = logging.getLogger('benchmark_passport')
LOAD_RATIO = 2.0       # load1/cpu difference (absolute, in load per CPU) above this is "heavy"
LOAD_ABS = 0.5


def sha256_file(path):
    if not path:
        return None
    try:
        h = hashlib.sha256()
        with open(path, 'rb') as f:
            for chunk in iter(lambda: f.read(1 << 20), b''):
                h.update(chunk)
        return h.hexdigest()
    except OSError as e:
        log.warning('cannot hash %s: %s', path, e)
        return None


def _git(args, cwd):
    try:
        r = subprocess.run(['git'] + args, cwd=cwd, capture_output=True, text=True, timeout=10)
        return r.stdout.strip() if r.returncode == 0 else None
    except (OSError, subprocess.SubprocessError) as e:
        log.warning('git unavailable: %s', e)
        return None


def git_info(cwd='.'):
    commit = _git(['rev-parse', 'HEAD'], cwd)
    if commit is None:
        log.warning('no git commit found in %s', cwd)
        return {'commit': None, 'dirty': None}
    status = _git(['status', '--porcelain', '--untracked-files=no'], cwd)
    return {'commit': commit, 'dirty': None if status is None else bool(status)}


def host_info():
    try:
        load = os.getloadavg()[0]
    except (OSError, AttributeError):
        load = None
    return {'cpu_count': os.cpu_count(), 'load1': load, 'platform': platform.platform()}


def build_card(params=None, world=None, seed=None, launch=None, metrics=None, cwd='.'):
    card = {
        'created': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        'git': git_info(cwd),
        'params_sha256': sha256_file(params), 'params_file': params,
        'world_sha256': sha256_file(world), 'world_file': world,
        'seed': seed,
        'host': host_info(),
        'python': platform.python_version(),
        'ros_distro': os.environ.get('ROS_DISTRO'),
        'launch_command': launch,
        'metrics': dict(metrics or {}),
    }
    log.info('card: commit=%s dirty=%s world=%s params=%s', card['git']['commit'], card['git']['dirty'],
             (card['world_sha256'] or '-')[:8], (card['params_sha256'] or '-')[:8])
    return card


def _get(d, path):
    for k in path.split('.'):
        d = d.get(k) if isinstance(d, dict) else None
    return d


FIELDS = ['git.commit', 'git.dirty', 'params_sha256', 'world_sha256', 'seed', 'host.cpu_count', 'python',
          'ros_distro', 'launch_command']


def diff_cards(a, b):
    """Returns {'changes': [{field, a, b}], 'metric_changes': [...], 'warnings': [...], 'comparable': bool}."""
    changes = []
    for f in FIELDS:
        va, vb = _get(a, f), _get(b, f)
        if va != vb:
            changes.append({'field': f, 'a': va, 'b': vb})
    ma, mb = a.get('metrics') or {}, b.get('metrics') or {}
    mchanges = [{'metric': k, 'a': ma.get(k), 'b': mb.get(k)} for k in sorted(set(ma) | set(mb))
                if ma.get(k) != mb.get(k)]
    warnings = []
    wa, wb = a.get('world_sha256'), b.get('world_sha256')
    if wa != wb:
        warnings.append('NON-COMPARABLE: different world hash' if wa and wb
                        else 'NON-COMPARABLE: world hash missing on one or both cards')
    ca, cb = _get(a, 'host.cpu_count') or 1, _get(b, 'host.cpu_count') or 1
    la, lb = _get(a, 'host.load1'), _get(b, 'host.load1')
    if la is not None and lb is not None:
        na, nb = la / ca, lb / cb
        if abs(na - nb) > LOAD_ABS and max(na, nb) > LOAD_RATIO * max(min(na, nb), 0.05):
            warnings.append(f'NON-COMPARABLE: heavy load difference ({na:.2f} vs {nb:.2f} load/cpu)')
    if _get(a, 'git.dirty') or _get(b, 'git.dirty'):
        warnings.append('note: a run was on a dirty tree (commit does not pin the code)')
    if _get(a, 'host.cpu_count') != _get(b, 'host.cpu_count'):
        warnings.append('note: different CPU count')
    comparable = not any(w.startswith('NON-COMPARABLE') for w in warnings)
    for w in warnings:
        log.warning(w)
    log.info('%d field changes, %d metric changes, comparable=%s', len(changes), len(mchanges), comparable)
    return {'changes': changes, 'metric_changes': mchanges, 'warnings': warnings, 'comparable': comparable}


def flat_numeric_metrics(data):
    """Top-level int/float values of a benchmark report dict (bools and nested values skipped)."""
    return {k: v for k, v in (data or {}).items()
            if isinstance(v, (int, float)) and not isinstance(v, bool)}


def write_card(out, params=None, world=None, seed=None, launch=None, metrics=None, cwd='.'):
    """In-process equivalent of `make`: build the card and write it to `out`. Returns the card."""
    card = build_card(params, world, seed, launch, metrics, cwd)
    with open(out, 'w') as f:
        json.dump(card, f, indent=2)
    log.info('wrote %s', out)
    return card


def _parse_metric(s):
    k, _, v = s.partition('=')
    try:
        v = float(v)
    except ValueError:
        pass
    return k, v


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    m = sub.add_parser('make')
    m.add_argument('--out', required=True)
    m.add_argument('--params')
    m.add_argument('--world')
    m.add_argument('--seed', type=int)
    m.add_argument('--launch')
    m.add_argument('--metric', action='append', default=[], help='name=value, repeatable')
    m.add_argument('--repo', default='.')
    d = sub.add_parser('diff')
    d.add_argument('a')
    d.add_argument('b')
    ap.add_argument('-v', '--verbose', action='store_true')
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO, format='%(levelname)s %(message)s')
    if a.cmd == 'make':
        write_card(a.out, a.params, a.world, a.seed, a.launch, dict(_parse_metric(s) for s in a.metric), a.repo)
        return 0
    try:
        with open(a.a) as fa, open(a.b) as fb:
            res = diff_cards(json.load(fa), json.load(fb))
    except (OSError, ValueError) as e:
        log.error('cannot read cards: %s', e)
        return 2
    print(json.dumps(res, indent=2))
    return 0 if res['comparable'] else 1


if __name__ == '__main__':
    sys.exit(main())
