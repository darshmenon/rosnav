#!/usr/bin/env python3
"""Offline study for eval/cp_critic_rule.md: cv, commit-side and the collision-probability critic. No ROS, no sim.

    python3 cp_vs_commit_study.py [--first-seed 300] [--seeds 30]
Harness B = crossing_commit stand-in (cv, commit, cp); harness A = ttc_critic MPPI-lite unicycle (none, ttc, cp).
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import crossing_commit as cm  # noqa: E402
import crossing_core as cc  # noqa: E402
import ttc_critic as tc  # noqa: E402


def harness_a(seeds, first):
    rows = {}
    for kind in cc.KINDS:
        for arm in ('none', 'ttc', 'cp'):
            rs = [tc.run_trial(arm, kind, s) for s in range(first, first + seeds)]
            rows[(kind, arm)] = {
                'clean': sum(r['success'] and r['contacts'] == 0 for r in rs),
                'any_contact': sum(r['contacts'] > 0 for r in rs),
                'invalid': sum(not r['valid'] for r in rs),
                'frozen': round(sum(r['frozen_s'] for r in rs) / len(rs), 1),
                'time': round(sum(r['time_s'] for r in rs if r['time_s'] is not None) /
                              max(1, sum(r['time_s'] is not None for r in rs)), 1)}
    return rows


def harness_b(seeds, first, noises=(0.0, 0.2)):
    rows = {}
    for noise in noises:
        for kind in cc.KINDS:
            for pol in ('cv', 'commit', 'cp'):
                r = cm.run(kind, pol, seeds, first_seed=first, vel_noise=noise)
                rows[(noise, kind, pol)] = {'clean': r['clean'], 'any_contact': r['any_contact'],
                                            'frozen': r['mean_frozen_s'], 'time': r['mean_time_s']}
    return rows


def decide(b, a, seeds):
    def passes_b(pol):
        return all(b[(n, 'head_on', pol)]['clean'] >= 27 and
                   b[(n, 'crossing', pol)]['clean'] >= b[(n, 'crossing', 'cv')]['clean'] - 1 for n in (0.0, 0.2))
    pa = (a[('head_on', 'cp')]['clean'] > a[('head_on', 'ttc')]['clean'] and
          a[('crossing', 'cp')]['clean'] >= a[('crossing', 'ttc')]['clean'] - 2)

    def total(pol):
        return sum(v['clean'] for (n, k, p), v in b.items() if p == pol)
    cb, cc_ = passes_b('commit'), passes_b('cp')
    if cb and not cc_:
        who = 'commit-side (rule 1)'
    elif cc_ and pa and total('cp') >= total('commit') + 2:
        who = 'the critic (rule 2)'
    elif cb and cc_:
        who = 'no winner on this evidence (rule 3)'
    elif not cb and not cc_:
        who = 'neither (rule 4)'
    else:
        who = 'commit-side does not pass B but the critic does while failing A: no winner (outside rules 1-4, reported as is)'
    return {'commit_passes_B': cb, 'cp_passes_B': cc_, 'cp_passes_A': pa,
            'clean_sum_commit': total('commit'), 'clean_sum_cp': total('cp'), 'decision': who}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--first-seed', type=int, default=300)
    ap.add_argument('--seeds', type=int, default=30)
    a = ap.parse_args(argv)
    b = harness_b(a.seeds, a.first_seed)
    print(f'Harness B (stand-in), seeds {a.first_seed}-{a.first_seed + a.seeds - 1}')
    print('| vel noise | kind | policy | clean | any contact | mean frozen s | mean time s |\n|---|---|---|---|---|---|---|')
    for (n, k, p), v in b.items():
        print(f"| {n} | {k} | {p} | {v['clean']} | {v['any_contact']} | {v['frozen']} | {v['time']} |")
    ha = harness_a(a.seeds, a.first_seed)
    print(f'\nHarness A (MPPI-lite unicycle), seeds {a.first_seed}-{a.first_seed + a.seeds - 1}')
    print('| kind | arm | clean | any contact | invalid | mean frozen s | mean time s |\n|---|---|---|---|---|---|---|')
    for (k, arm), v in ha.items():
        print(f"| {k} | {arm} | {v['clean']} | {v['any_contact']} | {v['invalid']} | {v['frozen']} | {v['time']} |")
    print('\nDecision per eval/cp_critic_rule.md:', decide(b, ha, a.seeds))
    return 0


if __name__ == '__main__':
    sys.exit(main())
