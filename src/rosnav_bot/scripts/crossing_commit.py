#!/usr/bin/env python3
"""Commit-to-a-side policy for head-on encounters, scored in the kinematic stand-in (no ROS, no Gazebo).

Same trials and the same judge as scripts/crossing_oracle.py (crossing_core.make_trial / Score). The stand-in is NOT
Gazebo: perfect tracking, perfect knowledge of the mover's position and (constant) velocity, no costmap, no
acceleration limit, and the mover walks through a stopped robot. A result here is a hypothesis for a later sim run.

Policies (robot drives along +x toward the goal; it can also shift sideways at LATERAL_SPEED):
  cv       models the repo's `cv` arm: predict the mover at constant velocity; if it would come within the keepout of
           the robot's straight path inside HORIZON seconds, stop and wait until the prediction is clear.
  commit   cv's waiting for movers that cross, but for a mover that comes at the robot (head-on type) pick a side
           once the closing distance is under D_COMMIT, shift to SIDE_OFFSET on that side, hold it (hysteresis, below)
           until the mover is behind the robot, then come back to the line.
  commit+t as commit, plus a frozen-timeout: if the robot has stood still FORCE_AFTER_S while a collision is predicted,
           force a sidestep whatever the mover type.

Side choice: away from where the mover will pass (sign of its lateral position at closest approach); a tie goes left.
Hysteresis: the side flips only if the predicted gap on the held side stays under FLIP_GAP for FLIP_HOLD_S AND the other
side is better by FLIP_MARGIN; so a mover that swerves late can still be dodged, a noisy estimate cannot flip it.
"""
import argparse
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import numpy as np  # noqa: E402
import crossing_core as cc  # noqa: E402
import ttc_critic as tcc  # noqa: E402
from crossing_oracle import mover_pos  # noqa: E402

DT = 0.05
HORIZON = 3.0           # s of constant-velocity prediction
KEEPOUT = 0.8           # m centre-to-centre-line distance under which a predicted pass counts as a collision
D_COMMIT = 4.0          # m closing distance at which a side is picked
SIDE_OFFSET = 1.0       # m lateral offset held while passing
LATERAL_SPEED = 0.3     # m/s sideways shift rate
HEADON_COS = 0.8        # mover heading within acos(0.8) of straight at the robot counts as head-on type
FLIP_GAP, FLIP_HOLD_S, FLIP_MARGIN = 0.15, 0.5, 0.3
FORCE_AFTER_S = 2.0
VEL_EMA = 0.1           # weight of a new velocity sample in the smoothed estimate
HEADON_HOLD_S = 1.0     # the head-on type must hold this long before a side is picked


def mover_vel(trial, t):
    moving = trial['speed'] * t < trial['travel']
    s = trial['speed'] if moving else 0.0
    return (s * math.cos(trial['heading']), s * math.sin(trial['heading']))


def predicted_pass(robot, v_robot, mover, v_mover, horizon=HORIZON):
    """(time of closest approach, lateral miss in the robot's y, centre distance then) under constant velocities."""
    px, py = mover[0] - robot[0], mover[1] - robot[1]
    ux, uy = v_mover[0] - v_robot[0], v_mover[1] - v_robot[1]
    uu = ux * ux + uy * uy
    t = 0.0 if uu < 1e-9 else min(max(-(px * ux + py * uy) / uu, 0.0), horizon)
    cx, cy = px + ux * t, py + uy * t
    return t, cy, math.hypot(cx, cy)


def _headon_type(v_mover, speed):
    s = math.hypot(*v_mover)
    return s > 1e-6 and (-v_mover[0] / s) >= HEADON_COS


class Policy:
    def __init__(self, name, force_after_s=FORCE_AFTER_S):
        self.name, self.force_after_s = name, force_after_s
        self.side = 0.0                 # 0 = not committed, else -1 / +1
        self.passed = False
        self.bad_s = 0.0
        self.still_s = 0.0
        self.forced = False
        self.v_est = None
        self.headon_s = 0.0

    def _gap_on_side(self, robot, mover, v_mover, side):
        r = (robot[0], side * SIDE_OFFSET)          # where the robot would be on that side
        _, cy, d = predicted_pass(r, (0.3, 0.0), mover, v_mover)
        return abs(cy) if d < 2.0 else d

    def step(self, robot, mover, v_mover, speed=0.3):
        """Return (forward speed, target lateral offset)."""
        self.v_est = v_mover if self.v_est is None else (
            self.v_est[0] + VEL_EMA * (v_mover[0] - self.v_est[0]), self.v_est[1] + VEL_EMA * (v_mover[1] - self.v_est[1]))
        v_mover = self.v_est
        t_ca, cy, dist = predicted_pass(robot, (speed, 0.0), mover, v_mover)
        threat = abs(cy) < KEEPOUT and t_ca < HORIZON and mover[0] - robot[0] > -0.5
        closing = math.hypot(mover[0] - robot[0], mover[1] - robot[1])
        if mover[0] < robot[0] - 0.5:
            self.passed = True
        self.headon_s = self.headon_s + DT if _headon_type(v_mover, speed) else 0.0
        headon = self.headon_s >= HEADON_HOLD_S
        if self.name == 'cv':
            return (0.0 if threat else speed), 0.0
        # commit / commit+t
        if self.side == 0.0 and not self.passed and threat and closing < D_COMMIT and \
                (headon or self.forced):
            self.side = -1.0 if cy > 0 else 1.0
            if abs(cy) < 0.05:
                self.side = 1.0
        if self.side != 0.0 and not self.passed:
            held = self._gap_on_side(robot, mover, v_mover, self.side)
            other = self._gap_on_side(robot, mover, v_mover, -self.side)
            self.bad_s = self.bad_s + DT if held < FLIP_GAP else 0.0
            if self.bad_s >= FLIP_HOLD_S and other > held + FLIP_MARGIN:
                self.side, self.bad_s = -self.side, 0.0
        target = self.side * SIDE_OFFSET if (self.side != 0.0 and not self.passed) else 0.0
        if self.side != 0.0 and not self.passed:
            return speed, target                        # keep moving while dodging
        return (0.0 if threat else speed), target

    def note(self, still, threat_now):
        self.still_s = self.still_s + DT if (still and threat_now) else 0.0
        if self.name == 'commit+t' and self.still_s >= self.force_after_s:
            self.forced = True


class CPPolicy:
    """Sampling controller with the collision-probability critic (ttc_critic.cp_cost). Candidates: forward speed x lateral target,
    each rolled out 3 s with the stand-in's own kinematics; cost = goal term + critic + a small switching cost (the warm-start of a real MPPI
    does this job). Not an MPPI: a greedy argmin over 21 candidates. Same interface as Policy."""
    SPEEDS = (0.0, 0.15, 0.3)
    TARGETS = (-1.2, -0.8, -0.4, 0.0, 0.4, 0.8, 1.2)

    def __init__(self, weight=60.0, switch_cost=2.0):
        self.weight, self.switch_cost = weight, switch_cost
        self.prev_target = 0.0
        self.name = 'cp'

    def _rollouts(self, robot, speed_scale):
        cands, meta = [], []
        steps = tcc.STEPS
        for f in self.SPEEDS:
            f = min(f, speed_scale)
            for target in self.TARGETS:
                x, y = robot[0], robot[1]
                tr = []
                for _ in range(steps):
                    dy = max(-LATERAL_SPEED * tcc.DT, min(LATERAL_SPEED * tcc.DT, target - y))
                    dx = f * tcc.DT
                    yaw = math.atan2(dy, dx) if dx else (math.copysign(math.pi / 2, dy) if dy else 0.0)
                    x, y = x + dx, y + dy
                    tr.append((x, y, yaw))
                cands.append(tr)
                meta.append((f, target))
        return np.array(cands), meta

    def step(self, robot, mover, v_mover, speed=0.3):
        traj, meta = self._rollouts(robot, speed)
        goal = (5.0, 0.0)
        end = traj[:, -1]
        cost = 4.0 * np.hypot(end[:, 0] - goal[0], end[:, 1] - goal[1]) + 1.5 * np.abs(traj[:, :, 1]).mean(axis=1)
        cost = cost + tcc.cp_cost(traj, [(mover[0], mover[1], v_mover[0], v_mover[1])], weight=self.weight)
        cost = cost + self.switch_cost * np.array([abs(t - self.prev_target) for _, t in meta]) / 1.2
        f, target = meta[int(cost.argmin())]
        self.prev_target = target
        return f, target

    def note(self, still, threat_now):
        pass


def run_trial(trial, policy_name, robot_speed=0.3, timeout=60.0, force_after_s=FORCE_AFTER_S, vel_noise=0.0):
    pol = CPPolicy() if policy_name == 'cp' else Policy(policy_name, force_after_s)
    rng = random.Random(f"noise:{trial['kind']}:{trial['seed']}")
    pos, yaw = [0.0, 0.0], 0.0
    score = cc.Score(trial['goal'])
    t = 0.0
    while t < timeout:
        m, vm = mover_pos(trial, t), mover_vel(trial, t)
        vm_seen = (vm[0] + rng.gauss(0, vel_noise), vm[1] + rng.gauss(0, vel_noise)) if vel_noise else vm
        fwd, target = pol.step((pos[0], pos[1], yaw), m, vm_seen, robot_speed)
        dy = max(-LATERAL_SPEED * DT, min(LATERAL_SPEED * DT, target - pos[1]))
        dx = fwd * DT
        if dx or dy:
            yaw = math.atan2(dy, dx) if dx else math.copysign(math.pi / 2, dy)
        pos = [pos[0] + dx, pos[1] + dy]
        driving = bool(dx or dy)
        _, cy, dist = predicted_pass((pos[0], pos[1]), (robot_speed, 0.0), m, vm_seen)
        pol.note(not driving, abs(cy) < KEEPOUT)
        score.add(t, (pos[0], pos[1], yaw), m, driving=driving)
        if score.reached_s is not None:
            break
        t += DT
    return score.result(timeout)


def run(kind, policy, seeds, first_seed=0, **kw):
    rows = [run_trial(cc.make_trial(kind, s), policy, **kw) for s in range(first_seed, first_seed + seeds)]
    n = len(rows)
    return {'kind': kind, 'policy': policy, 'n': n, 'success': sum(r['success'] for r in rows),
            'any_contact': sum(r['contacts'] > 0 for r in rows),
            'clean': sum(r['success'] and r['contacts'] == 0 for r in rows),
            'reached': sum(r['reached'] for r in rows),
            'mean_frozen_s': round(sum(r['frozen_s'] for r in rows) / n, 1),
            'mean_time_s': round(sum(r['time_s'] for r in rows if r['time_s'] is not None) /
                                 max(1, sum(r['time_s'] is not None for r in rows)), 1)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--seeds', type=int, default=30)
    ap.add_argument('--first-seed', type=int, default=0, help='first seed of the block (0-29 were used to tune the policy)')
    ap.add_argument('--vel-noise', type=float, default=0.0, help='std of per-tick noise on the mover velocity the policy sees, m/s')
    a = ap.parse_args(argv)
    print('| kind | policy | trials | success | any contact | clean success | reached | mean frozen s | mean time s |')
    print('|---|---|---|---|---|---|---|---|---|')
    for kind in cc.KINDS:
        for pol in ('cv', 'commit', 'commit+t', 'cp'):
            r = run(kind, pol, a.seeds, first_seed=a.first_seed, vel_noise=a.vel_noise)
            print(f"| {kind} | {pol} | {r['n']} | {r['success']} | {r['any_contact']} | {r['clean']} | "
                  f"{r['reached']} | {r['mean_frozen_s']} | {r['mean_time_s']} |")
    return 0


if __name__ == '__main__':
    sys.exit(main())
