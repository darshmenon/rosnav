#!/usr/bin/env python3
"""ttc_sampler.py: the time-to-collision sampling controller (ttc_critic.Controller, arm 'ttc') as a path follower. No ROS.

Same `solve()` / `reset()` signature as mpc_core.UnicycleMPC and lqr_core.UnicycleLQR, so mpc_controller.py runs it as
`solver:=ttc` (and slam_nav.launch.py `controller:=ttc`). One noisy MPPI-lite iteration around a warm-started sequence per
call, rollouts scored by distance to a lookahead point on the plan plus `ttc_cost` against the moving tracks, plus a hard
penalty for rollouts that put the footprint circles within `static_margin` of a scan point.

Offline stand-in results for the critic itself: docs/CP_CRITIC_STUDY.md (head_on 30 of 30 clean in the MPPI-lite harness).
This wrapper, the plan following and the scan handling have not been run with Nav2 or Gazebo.
"""
from __future__ import annotations

import math

import numpy as np

import ttc_critic as tc

SPEED_MOVING = 0.05      # obstacle rows with a speed at or above this (m/s) are movers, the rest are static scan points


class TTCSampler:
    def __init__(self, v_max=0.3, w_max=1.0, lookahead=1.2, weight=1.0, samples=300, static_margin=0.30, seed=0):
        self.v_max, self.w_max = v_max, w_max
        self.lookahead, self.weight, self.samples, self.static_margin = lookahead, weight, samples, static_margin
        self._seed = seed
        self._ctl = None
        self.reset()

    def reset(self):
        self._ctl = tc.Controller('ttc', self._seed, (0.0, 0.0), self.weight)
        self._ctl.extra_cost = None

    def _lookahead_point(self, state, path):
        """Point `lookahead` m further along the plan than the plan point nearest the robot (the plan end if shorter)."""
        d = np.hypot(path[:, 0] - state[0], path[:, 1] - state[1])
        i = int(d.argmin())
        run = 0.0
        while i < len(path) - 1 and run < self.lookahead:
            run += math.hypot(path[i + 1, 0] - path[i, 0], path[i + 1, 1] - path[i, 1])
            i += 1
        return float(path[i, 0]), float(path[i, 1])

    def _static_cost(self, pts):
        if len(pts) == 0:
            return None
        r = tc.FOOT_R + self.static_margin

        def cost(tr):
            hit = np.zeros(len(tr), bool)
            for (bx, by) in tc.FOOT_CIRCLES:
                cx = tr[:, :, 0] + bx * np.cos(tr[:, :, 2]) - by * np.sin(tr[:, :, 2])
                cy = tr[:, :, 1] + bx * np.sin(tr[:, :, 2]) + by * np.cos(tr[:, :, 2])
                d2 = (cx[:, :, None] - pts[None, None, :, 0]) ** 2 + (cy[:, :, None] - pts[None, None, :, 1]) ** 2
                hit |= (d2 < r * r).any(axis=(1, 2))
            return 1e3 * hit
        return cost

    def solve(self, state, v_now, w_now, path_xy, obstacles=None):
        """state (x, y, yaw); path_xy (N, 2); obstacles (M, 4) rows x, y, vx, vy. Returns (v, w, info)."""
        path = np.asarray(path_xy, float).reshape(-1, 2)
        if len(path) == 0 or not all(math.isfinite(v) for v in (*state, v_now, w_now)):
            return 0.0, 0.0, {'ok': False, 'why': 'no path or bad state'}
        obs = np.asarray(obstacles, float).reshape(-1, 4) if obstacles is not None and len(obstacles) else np.empty((0, 4))
        speed = np.hypot(obs[:, 2], obs[:, 3])
        tracks = [tuple(row) for row in obs[speed >= SPEED_MOVING]]
        static = obs[speed < SPEED_MOVING][:, :2]
        if len(static) > 200:                                      # nearest 200 are enough for a 3 s rollout
            d = np.hypot(static[:, 0] - state[0], static[:, 1] - state[1])
            static = static[np.argsort(d)[:200]]
        self._ctl.goal = self._lookahead_point(state, path)
        self._ctl.extra_cost = self._static_cost(static)
        v, w = self._ctl.step(tuple(state), tracks, samples=self.samples)
        v = float(min(max(v, 0.0), self.v_max))
        w = float(min(max(w, -self.w_max), self.w_max))
        return v, w, {'ok': True, 'goal': self._ctl.goal, 'tracks': len(tracks), 'static': len(static)}
