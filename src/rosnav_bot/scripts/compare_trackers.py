#!/usr/bin/env python3
"""
compare_trackers.py - offline comparison of the PID, LQR and MPC trackers on identical paths.

No ROS node, no Gazebo. The plant is an ideal unicycle (the commanded v, w are applied exactly for one
control period, no actuator lag, no noise), so this measures the control laws, not the robot.

  python3 compare_trackers.py --runs 10 --out tracker_comparison.md

Controllers
  pid_goal    pid_controller.py as shipped: heading PID toward the FINAL goal point, P on distance. It has no
              notion of a path, so on a curved path it cuts the corner. Gains are the node's defaults, except
              max_linear/max_angular are capped to the speed limits of the other two so the speeds are comparable.
  pid_carrot  the same law, with its goal moved to the point `lookahead` metres ahead along the path (the
              usual way to make a goal-seeker follow a path). Not part of the shipped node.
  lqr         lqr_core.UnicycleLQR, default config.
  mpc         mpc_core.UnicycleMPC, default config, no obstacles.

The PID law is re-stated here (it lives inside a ROS timer callback); the PID class itself is imported.
Start pose of run i: seeded lateral offset in +-0.2 m and heading offset in +-0.3 rad from the path start.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import platform
import statistics
import sys
import time
import types

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

try:
    import pid_controller as _pidmod
except ImportError:      # no ROS in this interpreter: the PID class does not need it
    for _n in ('rclpy', 'rclpy.node', 'geometry_msgs', 'geometry_msgs.msg', 'nav_msgs', 'nav_msgs.msg'):
        sys.modules.setdefault(_n, types.ModuleType(_n))
    sys.modules['rclpy.node'].Node = object
    sys.modules['geometry_msgs.msg'].Twist = object
    sys.modules['nav_msgs.msg'].Odometry = object
    import pid_controller as _pidmod
from lqr_core import LQRConfig, UnicycleLQR
from mpc_core import MPCConfig, UnicycleMPC, wrap

DT = 0.1             # control period (s); mpc_controller.py runs at 10 Hz
GOAL_TOL = 0.15      # m, mpc_controller.py default
T_MAX = 60.0         # s
V_MAX, W_MAX = 0.5, 1.5
SETTLE_S = 3.0       # XTE max is also reported after this long, so the start offset does not mask the tracking


# ---------------------------------------------------------------- paths
def _dense(pts, step=0.05):
    pts = np.asarray(pts, float)
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(1, int(math.ceil(np.hypot(*(b - a)) / step)))
        out.extend(a + (b - a) * (k / n) for k in range(1, n + 1))
    return np.array(out)


def path_straight():
    return _dense([(0, 0), (6, 0)])


def path_s_curve():
    x = np.linspace(0.0, 6.0, 241)                    # one sine period, amplitude 0.8 m, min radius ~1.1 m
    return np.stack([x, 0.8 * np.sin(2 * math.pi * x / 6.0)], axis=1)


def path_tight_turn():
    r = 0.4                                            # 90 degree left turn of radius 0.4 m
    a = np.linspace(0.0, math.pi / 2, 40)
    arc = np.stack([3.0 + r * np.sin(a), r - r * np.cos(a)], axis=1)
    return np.vstack([_dense([(0, 0), (3.0, 0)]), arc[1:], _dense([(3.0 + r, r), (3.0 + r, r + 1.5)])[1:]])


PATHS = {'straight': path_straight, 's_curve': path_s_curve, 'tight_turn': path_tight_turn}


# ---------------------------------------------------------------- controllers
class PidGoal:
    def __init__(self, carrot=0.0):
        self.carrot = carrot
        self.pid = _pidmod.PID(kp=2.5, ki=0.01, kd=0.35, out_min=-W_MAX, out_max=W_MAX, windup=1.0)
        self.first = True

    def solve(self, state, v, w, path):
        x, y, th = state
        gx, gy = path[-1]
        if self.carrot > 0.0:
            seg = np.hypot(*np.diff(path, axis=0).T)
            cum = np.concatenate(([0.0], np.cumsum(seg)))
            i0 = int(np.argmin(np.hypot(path[:, 0] - x, path[:, 1] - y)))
            j = int(np.searchsorted(cum, cum[i0] + self.carrot))
            gx, gy = path[min(j, len(path) - 1)]
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        err = math.atan2(math.sin(math.atan2(dy, dx) - th), math.cos(math.atan2(dy, dx) - th))
        ang = self.pid.compute(err, DT)
        align = max(0.0, 1.0 - abs(err) / math.radians(25.0))
        lin = min(0.6 * dist, V_MAX) * align
        return lin, ang


class Lqr:
    def __init__(self):
        self.c = UnicycleLQR(LQRConfig(dt=DT, v_max=V_MAX, w_max=W_MAX))

    def solve(self, state, v, w, path):
        a, b, _ = self.c.solve(state, v, w, path)
        return a, b


class Mpc:
    def __init__(self):
        self.c = UnicycleMPC(MPCConfig(v_max=V_MAX, w_max=W_MAX, control_dt=DT))

    def solve(self, state, v, w, path):
        a, b, _ = self.c.solve(state, v, w, path)
        return a, b


CONTROLLERS = {'pid_goal': lambda: PidGoal(), 'pid_carrot': lambda: PidGoal(carrot=0.5),
               'lqr': Lqr, 'mpc': Mpc}


# ---------------------------------------------------------------- simulation + metrics
def _nearest(path, p):
    """(distance, tangent heading) of the closest point on the polyline."""
    a, b = path[:-1], path[1:]
    ab = b - a
    t = np.clip(np.einsum('ij,ij->i', p - a, ab) / np.maximum(np.einsum('ij,ij->i', ab, ab), 1e-12), 0.0, 1.0)
    q = a + ab * t[:, None]
    d = np.hypot(*(q - p).T)
    i = int(np.argmin(d))
    return float(d[i]), math.atan2(ab[i, 1], ab[i, 0])


def run_one(make, path, seed):
    rng = np.random.default_rng(seed)
    lat, dth = rng.uniform(-0.2, 0.2), rng.uniform(-0.3, 0.3)
    th0 = math.atan2(path[1, 1] - path[0, 1], path[1, 0] - path[0, 0])
    nrm = np.array([-math.sin(th0), math.cos(th0)])
    x, y = path[0] + lat * nrm
    th = th0 + dth
    ctl = make()
    v = w = 0.0
    xte, her, solve_ms, dvs, dws = [], [], [], [], []
    reached, t = False, 0.0
    for _ in range(int(T_MAX / DT)):
        t0 = time.perf_counter()
        nv, nw = ctl.solve((x, y, th), v, w, path)
        solve_ms.append((time.perf_counter() - t0) * 1e3)
        nv, nw = float(np.clip(nv, 0.0, V_MAX)), float(np.clip(nw, -W_MAX, W_MAX))   # the shared actuator box
        dvs.append(abs(nv - v)); dws.append(abs(nw - w))
        v, w = nv, nw
        x += v * math.cos(th) * DT
        y += v * math.sin(th) * DT
        th = float(wrap(th + w * DT))
        t += DT
        d, tang = _nearest(path, np.array([x, y]))
        xte.append(d); her.append(abs(float(wrap(tang - th))))
        if math.hypot(*(path[-1] - np.array([x, y]))) < GOAL_TOL:
            reached = True
            break
    return {'reached': reached, 'time_s': t if reached else None, 'xte_mean': float(np.mean(xte)),
            'xte_max': float(np.max(xte)), 'xte_max_after': float(np.max(xte[int(SETTLE_S / DT):] or [0.0])), 'head_mean': float(np.mean(her)), 'head_max': float(np.max(her)),
            'max_dv': float(max(dvs)), 'max_dw': float(max(dws)), 'solve_ms': solve_ms,
            'end_err_m': math.hypot(*(path[-1] - np.array([x, y])))}


def pct(a, q):
    return float(np.percentile(a, q))


def summarise(rows):
    ms = [m for r in rows for m in r['solve_ms']]
    times = [r['time_s'] for r in rows if r['reached']]
    return {'runs': len(rows), 'reached': sum(r['reached'] for r in rows),
            'xte_mean': statistics.mean(r['xte_mean'] for r in rows), 'xte_max': max(r['xte_max'] for r in rows), 'xte_max_after': max(r['xte_max_after'] for r in rows),
            'head_mean': statistics.mean(r['head_mean'] for r in rows), 'head_max': max(r['head_max'] for r in rows),
            'time_median': statistics.median(times) if times else None,
            'max_dv': max(r['max_dv'] for r in rows), 'max_dw': max(r['max_dw'] for r in rows),
            'solve_median_ms': pct(ms, 50), 'solve_p95_ms': pct(ms, 95), 'steps': len(ms)}


def table(res, runs):
    L = ['| Path | Controller | Reached | XTE mean (m) | XTE max (m) | XTE max after 3 s (m) | Heading err mean (deg) | Heading err max (deg) |'
         ' Time to goal, median (s) | Max abs dv per step (m/s) | Max abs dw per step (rad/s) |'
         ' Solve median (ms) | Solve p95 (ms) |', '|' + '---|' * 13]
    for p, per in res.items():
        for c, s in per.items():
            tm = f"{s['time_median']:.1f}" if s['time_median'] is not None else 'n/a'
            L.append(f"| {p} | {c} | {s['reached']}/{s['runs']} | {s['xte_mean']:.3f} | {s['xte_max']:.3f} | {s['xte_max_after']:.3f} | "
                     f"{math.degrees(s['head_mean']):.1f} | {math.degrees(s['head_max']):.1f} | {tm} | "
                     f"{s['max_dv']:.3f} | {s['max_dw']:.3f} | {s['solve_median_ms']:.3f} | {s['solve_p95_ms']:.3f} |")
    return '\n'.join(L)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--runs', type=int, default=10)
    ap.add_argument('--out', default='tracker_comparison.md')
    ap.add_argument('--paths', default=','.join(PATHS))
    ap.add_argument('--controllers', default=','.join(CONTROLLERS))
    a = ap.parse_args()
    for names, known, flag in ((a.paths, PATHS, '--paths'), (a.controllers, CONTROLLERS, '--controllers')):
        unknown = [n for n in names.split(',') if n not in known]
        if unknown:
            ap.error(f'{flag}: unknown {unknown}; choose from {sorted(known)}')
    if a.runs < 1:
        ap.error('--runs must be >= 1')
    res = {}
    for pn in a.paths.split(','):
        path = PATHS[pn]()
        res[pn] = {}
        for cn in a.controllers.split(','):
            rows = [run_one(CONTROLLERS[cn], path, seed) for seed in range(a.runs)]
            res[pn][cn] = summarise(rows)
            print(pn, cn, {k: (round(v, 3) if isinstance(v, float) else v) for k, v in res[pn][cn].items()}, flush=True)
    txt = ('# Tracker comparison (offline, ideal unicycle)\n\n'
           f'{a.runs} runs per path and controller, control period {DT} s, goal tolerance {GOAL_TOL} m, '
           f'limit {T_MAX:.0f} s, v <= {V_MAX} m/s, |w| <= {W_MAX} rad/s. Start pose perturbed per run (seeds 0-{a.runs - 1}).\n'
           'XTE = distance to the path polyline; heading error = against the path tangent at the nearest point. '
           'The start offset is up to 0.2 m, so XTE max is mostly that offset; the column after 3 s shows the tracking itself. XTE mean and heading mean are averaged over runs, max columns are the worst run. '
           'Time to goal is the median over the runs that reached it. dv/dw are the largest command change in one control step. '
           'Solve time is one controller call, pooled over all steps.\n'
           f'Machine: {platform.processor() or platform.machine()}, Python {platform.python_version()}, '
           f'numpy {np.__version__}, load average {os.getloadavg()[0]:.1f} at the end of the run.\n\n'
           + table(res, a.runs) + '\n')
    with open(a.out, 'w') as f:
        f.write(txt)
    with open(os.path.splitext(a.out)[0] + '.json', 'w') as f:
        json.dump(res, f, indent=1)
    print(txt)


if __name__ == '__main__':
    main()
