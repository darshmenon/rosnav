#!/usr/bin/env python3
"""Stall hunter: fuzz decentral_nav_node.compute_velocity (no ROS, no sim) for "stuck short of goal" cases.

A case is a STALL when the robot is >= 0.25 m from its goal, nothing parked sits on the goal itself, and the
commanded speed is below `--min-speed`. Cases: a straight plan along +x, an optional 1.5 m-wide corridor (wall scan
points), and 0-2 neighbours (parked or moving) placed at random around the robot.

  python3 stall_hunter.py --n 2000 --ctrl mppi_prior          # summary + worst cases
  python3 stall_hunter.py --n 2000 --ctrl vo --json out.json
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import decentral_nav_node as dn  # noqa: E402


def make_case(rng):
    gd = float(rng.uniform(0.26, 1.6))
    goal = np.array([gd, 0.0])
    plan = np.stack([np.linspace(-1.5, gd, 40), np.zeros(40)], 1)
    corridor = bool(rng.random() < 0.6)
    scan = None
    if corridor:
        xs = np.arange(-2.0, gd + 1.0, 0.1)
        scan = np.concatenate([np.stack([xs, np.full_like(xs, 0.75)], 1), np.stack([xs, np.full_like(xs, -0.75)], 1)])
    k = int(rng.integers(0, 3))
    pos = [np.zeros(2)]
    vel = [np.zeros(2)]
    arrived = []
    for _ in range(k):
        r = rng.uniform(0.8, 2.5)
        a = rng.uniform(0, 2 * np.pi)
        p = np.array([r * np.cos(a), r * np.sin(a)])
        if corridor:
            p[1] = np.clip(p[1], -0.5, 0.5)
        pos.append(p)
        parked = rng.random() < 0.5
        vel.append(np.zeros(2) if parked else rng.uniform(-0.3, 0.3, 2))
        if parked:
            arrived.append(len(pos) - 1)
    return dict(gd=gd, plan=plan, scan=scan, pos=np.array(pos), vel=np.array(vel), arrived=arrived, corridor=corridor)


def run_case(ctrl, case, seed):
    vx, vy, info = dn.compute_velocity(ctrl, 0, case['pos'], case['vel'], case['plan'], scan_xy=case['scan'],
                                       rng=np.random.default_rng(seed), arrived=case['arrived'])
    return float(np.hypot(vx, vy)), info


def hunt(ctrl, n, seed=0, min_speed=0.03):
    rng = np.random.default_rng(seed)
    stalls = []
    for t in range(n):
        c = make_case(rng)
        sp, info = run_case(ctrl, c, t)
        if sp < min_speed:
            stalls.append(dict(case=t, ctrl=ctrl, goal_d=round(c['gd'], 2), corridor=c['corridor'],
                               neighbours=len(c['pos']) - 1, parked=len(c['arrived']), speed=round(sp, 3),
                               reason=info['reason'], blocked_cells=info['blocked_cells']))
    return stalls


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ctrl', default='mppi_prior', choices=['vo', 'mppi_prior', 'orca'])
    ap.add_argument('--n', type=int, default=1000)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--min-speed', type=float, default=0.03)
    ap.add_argument('--json', default='')
    a = ap.parse_args()
    s = hunt(a.ctrl, a.n, a.seed, a.min_speed)
    print(f'{a.ctrl}: {len(s)}/{a.n} stalls ({100 * len(s) / a.n:.1f}%)')
    for k in ('corridor', 'parked'):
        print(f'  by {k}:', {str(v): sum(1 for x in s if x[k] == v) for v in sorted({x[k] for x in s}, key=str)})
    for x in sorted(s, key=lambda x: x['goal_d'])[:8]:
        print('  ', x)
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(s, f, indent=1)


if __name__ == '__main__':
    main()
