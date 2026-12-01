#!/usr/bin/env python3
"""Record the live decentral_nav tick inputs/outputs to JSONL, then replay them offline (no ROS, no sim).

Why: a stall seen once in a 8-minute Gazebo run can be reproduced forever from the log.
  record : run the node with  -p record_path:=/tmp/robot2_ticks.jsonl   (default '' = off, behaviour unchanged)
  replay : python3 tick_replay.py replay /tmp/robot2_ticks.jsonl          # re-run controller, compare to live output
  stalls : python3 tick_replay.py stalls /tmp/robot2_ticks.jsonl          # stretches with ~zero command short of goal
  one tick, to debug a stall: replay_tick(rec) in a test / REPL.
Each line: t, ctrl, ns, pos, vel, arrived, ids, vmax, lookahead, scan, seed, yaw, v_prev, w_prev, vd (vx,vy after
hysteresis), v, w, goal_d, why, reason; 'plan' only on ticks where the plan changed (carried forward by the reader).
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))


def _r(a, n=3):
    return np.round(np.asarray(a, float), n).tolist()


class TickRecorder:
    """Append-only JSONL writer. Plan is written only when it changes; scan is thinned to <= 600 points."""

    def __init__(self, path, ctrl, ns, seed):
        self.f = open(path, 'a', buffering=1)
        self.meta = dict(ctrl=ctrl, ns=ns, seed=int(seed))
        self._plan = None

    def write(self, t, pos, vel, plan, scan, arrived, ids, vmax, lookahead, yaw, v_prev, w_prev, vd, v, w, goal_d,
              why, reason):
        rec = dict(self.meta, t=round(float(t), 3), pos=_r(pos), vel=_r(vel), arrived=list(arrived), ids=list(ids),
                   vmax=float(vmax), lookahead=float(lookahead), yaw=round(float(yaw), 4), v_prev=round(float(v_prev), 4),
                   w_prev=round(float(w_prev), 4), vd=_r(vd, 4), v=round(float(v), 4), w=round(float(w), 4),
                   goal_d=round(float(goal_d), 3), why=why, reason=reason)
        p = _r(plan)
        if p != self._plan:
            rec['plan'] = self._plan = p
        if scan is not None and len(scan):
            s = np.asarray(scan, float)
            if len(s) > 600:
                s = s[np.linspace(0, len(s) - 1, 600).astype(int)]
            rec['scan'] = _r(s)
        self.f.write(json.dumps(rec) + '\n')

    def close(self):
        self.f.close()


def load(path):
    """Yield records with 'plan' carried forward."""
    plan = None
    with open(path) as f:
        for line in f:
            r = json.loads(line)
            plan = r.get('plan', plan)
            r['plan'] = plan
            yield r


def replay(path, tol=0.02):
    """Re-run compute_velocity + hysteresis from the recorded inputs. Returns dict(n, mismatches=[...])."""
    import decentral_nav_node as dn
    recs = list(load(path))
    if not recs:
        return dict(n=0, mismatches=[])
    rng = np.random.default_rng(recs[0]['seed'])
    hyst = dn.HeadingHysteresis()
    bad = []
    for k, r in enumerate(recs):
        scan = np.array(r['scan']) if r.get('scan') else None
        vx, vy, info = dn.compute_velocity(r['ctrl'], 0, np.array(r['pos']), np.array(r['vel']), np.array(r['plan']),
                                           scan, rng, r['vmax'], r['lookahead'], r['arrived'], ids=r['ids'])
        vx, vy, _ = hyst.update(vx, vy)
        if np.hypot(vx - r['vd'][0], vy - r['vd'][1]) > tol:
            bad.append(dict(tick=k, t=r['t'], live=r['vd'], replay=[round(vx, 3), round(vy, 3)], why=info['why']))
    return dict(n=len(recs), mismatches=bad)


def stalls(path, min_speed=0.03, min_ticks=20, min_goal_d=0.25):
    """Runs of >= min_ticks consecutive ticks with |v| < min_speed while goal_d > min_goal_d."""
    out, run = [], []
    for k, r in enumerate(load(path)):
        if abs(r['v']) < min_speed and r['goal_d'] > min_goal_d:
            run.append((k, r))
            continue
        if len(run) >= min_ticks:
            out.append(run)
        run = []
    if len(run) >= min_ticks:
        out.append(run)
    return [dict(first_tick=g[0][0], last_tick=g[-1][0], t0=g[0][1]['t'], t1=g[-1][1]['t'],
                 goal_d=g[0][1]['goal_d'], why=g[0][1]['why'], reason=g[0][1]['reason'],
                 n_neigh=len(g[0][1]['pos']) - 1) for g in out]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['replay', 'stalls'])
    ap.add_argument('path')
    a = ap.parse_args()
    if a.cmd == 'replay':
        r = replay(a.path)
        print(f"{r['n']} ticks, {len(r['mismatches'])} differ from live output")
        for m in r['mismatches'][:10]:
            print('  ', m)
    else:
        s = stalls(a.path)
        print(f'{len(s)} stall stretch(es)')
        for x in s:
            print('  ', x)


if __name__ == '__main__':
    main()
