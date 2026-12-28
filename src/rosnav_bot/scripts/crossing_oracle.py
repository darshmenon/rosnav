#!/usr/bin/env python3
"""Offline passability check for the crossing / head-on scenarios (no ROS, no Gazebo).

Drives a kinematic stand-in robot through crossing_core's own trials and scores it with crossing_core.Score,
so "success" means exactly what the benchmark means. Policies (all follow a path at robot_speed, yaw = path tangent):
  straight  drive straight to the goal, ignore the mover
  wait      straight, but stop while the mover is closer than WAIT_GAP, resume when it is past or far
  sidestep  oracle: knows the mover's line, drives a path offset to the side away from it (head-on) or
            waits at the edge of the lane (crossing is left to `wait`)
Caution: the judge only counts a contact as a failure if it began while the robot was commanded to move, and this
stand-in lets the mover walk THROUGH a stopped robot, so `wait` "passes" here with any_contact > 0. In Gazebo a mover
cannot pass through a robot, so read `any_contact` too; only a policy with 0 any_contact is a real pass.

This says whether the scenario CAN be passed by some behaviour under the judge. It says nothing about Nav2: no
costmap, no acceleration limits, perfect tracking and perfect knowledge of the mover.

    crossing_oracle.py [--seeds 30] [--kind head_on|crossing] [--policy straight|wait|sidestep]
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import crossing_core as cc  # noqa: E402

DT = 0.05
WAIT_GAP = 1.2          # m of footprint gap under which `wait` stops
SIDE_OFFSET = 1.0       # m lateral offset of the sidestep path (mover line within 0.2 m, radius 0.25, half width 0.25)


def mover_pos(trial, t):
    d = min(trial['speed'] * t, trial['travel'])
    return (trial['start'][0] + d * math.cos(trial['heading']), trial['start'][1] + d * math.sin(trial['heading']))


def _path(trial, policy):
    gx, gy = trial['goal']
    if policy == 'sidestep' and trial['kind'] == 'head_on':
        side = -1.0 if trial['start'][1] >= 0 else 1.0        # away from the side the mover leans to
        o = side * SIDE_OFFSET
        return [(0.0, 0.0), (1.0, o), (gx - 1.0, o), (gx, gy)]
    return [(0.0, 0.0), (gx, gy)]


def run_trial(trial, policy, robot_speed=0.3, timeout=60.0):
    pts = _path(trial, policy)
    seg, pos, yaw = 0, pts[0], 0.0
    score = cc.Score(trial['goal'])
    t = 0.0
    while t < timeout:
        m = mover_pos(trial, t)
        driving = True
        if policy in ('wait', 'sidestep') and cc.clearance((pos[0], pos[1], yaw), m) < WAIT_GAP:
            ahead = (m[0] - pos[0]) * math.cos(yaw) + (m[1] - pos[1]) * math.sin(yaw)
            if ahead > -0.3 and not (policy == 'sidestep' and trial['kind'] == 'head_on'):
                driving = False
        if driving and seg < len(pts) - 1:
            tx, ty = pts[seg + 1]
            d = math.hypot(tx - pos[0], ty - pos[1])
            step = robot_speed * DT
            yaw = math.atan2(ty - pos[1], tx - pos[0])
            if d <= step:
                pos, seg = (tx, ty), seg + 1
            else:
                pos = (pos[0] + step * math.cos(yaw), pos[1] + step * math.sin(yaw))
        score.add(t, (pos[0], pos[1], yaw), m, driving=driving)
        if score.reached_s is not None:
            break
        t += DT
    return score.result(timeout)


def run(kind, policy, seeds, goal_distance=5.0, robot_speed=0.3):
    rows = [run_trial(cc.make_trial(kind, s, goal_distance, robot_speed), policy, robot_speed) for s in range(seeds)]
    return {'kind': kind, 'policy': policy, 'n': len(rows),
            'success': sum(r['success'] for r in rows),
            'reached': sum(r['reached'] for r in rows),
            'moving_contacts': sum(r['moving_contacts'] > 0 for r in rows),
            'any_contact': sum(r['contacts'] > 0 for r in rows),
            'no_interaction': sum(not r['interaction'] for r in rows),
            'mean_frozen_s': round(sum(r['frozen_s'] for r in rows) / len(rows), 1)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--seeds', type=int, default=30)
    ap.add_argument('--kind', choices=cc.KINDS)
    ap.add_argument('--policy', choices=('straight', 'wait', 'sidestep'))
    a = ap.parse_args(argv)
    print('| kind | policy | trials | success | reached | moving contact | any contact | no interaction | mean frozen s |')
    print('|---|---|---|---|---|---|---|---|---|')
    for kind in ([a.kind] if a.kind else cc.KINDS):
        for pol in ([a.policy] if a.policy else ('straight', 'wait', 'sidestep')):
            r = run(kind, pol, a.seeds)
            print(f"| {kind} | {pol} | {r['n']} | {r['success']} | {r['reached']} | {r['moving_contacts']} | "
                  f"{r['any_contact']} | {r['no_interaction']} | {r['mean_frozen_s']} |")
    return 0


if __name__ == '__main__':
    sys.exit(main())
