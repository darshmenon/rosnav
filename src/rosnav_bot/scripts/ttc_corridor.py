"""Narrow corridor with loiterers and walkers: where stop-and-wait can stall. Synthetic study v3, no ROS.
Rule and setup are in overnight/rosnav.md (written before the run)."""
import json
import math
import sys

import numpy as np

import crossing_core as core
import ttc_critic as tc

HALF_W, LENGTH, TIMEOUT = 0.9, 8.0, 90.0
ARMS = (('none', 'none', 1.0), ('stop', 'stop', 1.0), ('vo', 'vo', 1.0), ('shadow x1', 'shadow', 1.0),
        ('ttc x1', 'ttc', 1.0), ('ttc x2', 'ttc', 2.0))


def make_corridor(seed):
    """[(x, y, vx, vy)] at t=0: two loiterers on alternating sides, 1-2 walkers coming the other way."""
    rng = np.random.default_rng(f'corridor{seed}'.__hash__() & 0xFFFFFFFF if False else 5000 + seed)
    side = rng.choice((-1.0, 1.0))
    movers = [(2.5, side * rng.uniform(0.2, 0.35), 0.0, 0.0), (5.0, -side * rng.uniform(0.2, 0.35), 0.0, 0.0)]
    for _ in range(int(rng.integers(1, 3))):
        movers.append((LENGTH + rng.uniform(0.5, 4.0), rng.uniform(-0.5, 0.5), -rng.uniform(0.3, 0.5), 0.0))
    return movers


def run_trial(label, arm, weight, seed, timeout=TIMEOUT):
    movers = make_corridor(seed)
    ctl = tc.Controller(arm, seed, (LENGTH, 0.0), weight)
    ctl.half_width = HALF_W
    nrng = np.random.default_rng(10_000 + seed)
    robot, t, contacts, wall = [0.0, 0.0, 0.0], 0.0, 0, 0
    touching = set()
    reached = None
    while t < timeout:
        pos = [(x + vx * t, y + vy * t) for (x, y, vx, vy) in movers]
        pos = [(max(px, -3.0), py) for (px, py) in pos]            # walkers stop at the corridor end
        tracks = [(px + nrng.normal(0, .05), py + nrng.normal(0, .05), m[2] + nrng.normal(0, .05),
                   m[3] + nrng.normal(0, .05)) for (px, py), m in zip(pos, movers) if -3.0 < px < LENGTH + 5]
        v, w = ctl.step(tuple(robot), tracks)
        robot[2] += w * tc.DT
        robot[0] += v * math.cos(robot[2]) * tc.DT
        robot[1] += v * math.sin(robot[2]) * tc.DT
        t += tc.DT
        driving = v > 0.01 or abs(w) > 0.05
        for i, p in enumerate(pos):
            hit = core.clearance(tuple(robot), p) < 0
            if hit and i not in touching and driving:
                contacts += 1
            (touching.add if hit else touching.discard)(i)
        if abs(robot[1]) + 0.25 > HALF_W:
            wall = 1 if not wall else wall
        if math.hypot(robot[0] - LENGTH, robot[1]) < 0.35:
            reached = t
            break
    ok = reached is not None and contacts == 0 and not wall
    return dict(label=label, seed=seed, success=ok, reached=reached is not None, contacts=contacts, wall=wall,
                time_s=None if reached is None else round(reached, 1), end_x=round(robot[0], 2))


def verdict(rows):
    def agg(label):
        r = [x for x in rows if x['label'] == label]
        ok = [x for x in r if x['success']]
        return dict(n=len(r), success=len(ok), contacts=sum(x['contacts'] + x['wall'] > 0 for x in r),
                    stalled=sum(not x['reached'] for x in r),
                    mean_time=round(sum(x['time_s'] for x in ok) / len(ok), 1) if ok else None)
    labels = [a[0] for a in ARMS]
    a = {l: agg(l) for l in labels}
    ref = max(('stop', 'vo'), key=lambda l: a[l]['success'])
    for l in ('shadow x1', 'ttc x1', 'ttc x2'):
        if a[ref]['success'] >= 17:
            a[l]['verdict'] = 'uninformative (reference succeeds in >= 17 of 20)'
        else:
            ok = a[l]['success'] >= a[ref]['success'] + 3 and a[l]['mean_time'] is not None \
                and a[ref]['mean_time'] is not None and a[l]['mean_time'] <= 1.5 * a[ref]['mean_time']
            a[l]['verdict'] = 'pass' if ok else 'does not beat ' + ref
    return ref, a


if __name__ == '__main__':
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 20
    rows = [run_trial(l, a, w, s) for s in range(n) for (l, a, w) in ARMS]
    ref, agg = verdict(rows)
    print('reference baseline:', ref)
    print(json.dumps(agg, indent=1))
