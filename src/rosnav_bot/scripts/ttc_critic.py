"""Time-to-collision MPPI critic and a shadow (dynamic-obstacle layer) critic, plus a synthetic study loop. Pure Python + numpy.

Both critics score a batch of rollouts (N, T, 3: x, y, yaw at times dt, 2dt, ...) against tracked movers
(x, y, vx, vy). `ttc_cost` uses constant-velocity prediction and the robot footprint of crossing_core.clearance;
`shadow_cost` uses the same current + velocity-projected circles that dynamic_obstacle_predictor puts in its mask.
Not a Nav2 plugin: this is the design and its synthetic test bench.
"""
import math

import numpy as np

import crossing_core as core

DT, STEPS = 0.1, 30
V_MAX, W_MAX = 0.3, 1.0
SAFE_GAP = 0.25          # m of footprint-to-mover gap that counts as a near miss
FOOT_CIRCLES = ((-0.05, 0.0), (0.15, 0.0), (0.35, 0.0))    # body-frame centres covering the footprint
FOOT_R = 0.28


def rollouts(state, controls):
    """state (x, y, yaw); controls (N, T, 2) of (v, w). Returns (N, T, 3)."""
    n, t, _ = controls.shape
    out = np.empty((n, t, 3))
    x = np.full(n, state[0])
    y = np.full(n, state[1])
    th = np.full(n, state[2])
    for k in range(t):
        th = th + controls[:, k, 1] * DT
        x = x + controls[:, k, 0] * np.cos(th) * DT
        y = y + controls[:, k, 0] * np.sin(th) * DT
        out[:, k] = np.stack([x, y, th], axis=1)
    return out


def _gaps(traj, tracks):
    """(N, T) smallest circle-to-mover gap at every step, movers moving at constant velocity."""
    n, t, _ = traj.shape
    times = (np.arange(t) + 1) * DT
    gap = np.full((n, t), np.inf)
    for (mx, my, vx, vy) in tracks:
        px, py = mx + vx * times, my + vy * times
        for (bx, by) in FOOT_CIRCLES:
            cx = traj[:, :, 0] + bx * np.cos(traj[:, :, 2]) - by * np.sin(traj[:, :, 2])
            cy = traj[:, :, 1] + bx * np.sin(traj[:, :, 2]) + by * np.cos(traj[:, :, 2])
            gap = np.minimum(gap, np.hypot(cx - px, cy - py) - FOOT_R - core.MOVER_RADIUS)
    return gap


def ttc_cost(traj, tracks, weight=60.0, horizon_s=DT * STEPS):
    """Zero when every rollout step stays SAFE_GAP clear. Otherwise the cost grows as the first violation comes
    sooner, as the worst penetration gets deeper, and the longer it stays inside the gap, so samples
    that all violate at step 0 still differ (braking or opening the gap is cheaper than driving on)."""
    if not tracks:
        return np.zeros(len(traj))
    g = _gaps(traj, tracks)
    bad = g < SAFE_GAP
    any_bad = bad.any(axis=1)
    first = np.where(any_bad, bad.argmax(axis=1), traj.shape[1])
    t_first = (first + 1) * DT                      # index k is time (k+1)*DT
    urgency = np.clip((horizon_s - t_first) / horizon_s, 0.0, 1.0)
    depth = np.clip(SAFE_GAP - g, 0.0, SAFE_GAP).max(axis=1) / SAFE_GAP         # capped at contact (gap 0) so
    dwell = np.clip(SAFE_GAP - g, 0.0, SAFE_GAP).mean(axis=1) / SAFE_GAP        # time-averaged penetration: leaving fast < staying
    soft = weight * (urgency ** 2 + 2.0 * depth + dwell) * any_bad
    return soft + weight * 4 * (g < 0).any(axis=1)


def cp_cost(traj, tracks, weight=60.0, sigma_v=0.1, n_mc=24, stride=2, seed=0, near_gap=0.15):
    """Collision-probability critic (DRA-MPPI idea, offline stand-in; secondhand description, see HEAD_ON_RESEARCH_NOTES.md).

    For each rollout, sample the mover's velocity n_mc times from N(estimate, sigma_v) per component, predict constant
    velocity, and take the share of samples that touch (gap < 0) and that come within `near_gap`. Cost =
    weight * (4 * P(touch) + P(near)). Common random numbers (fixed seed) so rollouts are compared on the same futures.
    Smooth in the rollout, unlike ttc_cost's first-violation shape: a rollout that only clips the mover in a few samples
    costs less than one that always hits."""
    if not tracks:
        return np.zeros(len(traj))
    rng = np.random.default_rng(seed)
    idx = np.arange(stride - 1, traj.shape[1], stride)
    times = (idx + 1) * DT
    tr = traj[:, idx]
    n = len(traj)
    touch = np.zeros((n, n_mc), bool)
    near = np.zeros((n, n_mc), bool)
    for (mx, my, vx, vy) in tracks:
        dv = rng.normal(0.0, sigma_v, (n_mc, 2))
        px = mx + (vx + dv[:, 0])[:, None] * times[None, :]          # (n_mc, T')
        py = my + (vy + dv[:, 1])[:, None] * times[None, :]
        for (bx, by) in FOOT_CIRCLES:
            cx = tr[:, :, 0] + bx * np.cos(tr[:, :, 2]) - by * np.sin(tr[:, :, 2])      # (n, T')
            cy = tr[:, :, 1] + bx * np.sin(tr[:, :, 2]) + by * np.cos(tr[:, :, 2])
            gap = np.hypot(cx[:, None, :] - px[None], cy[:, None, :] - py[None]) - FOOT_R - core.MOVER_RADIUS
            touch |= (gap < 0).any(axis=2)
            near |= (gap < near_gap).any(axis=2)
    return weight * (4.0 * touch.mean(axis=1) + near.mean(axis=1))


def shadow_points(track, horizon=1.5, steps=3, min_speed=0.05):
    """Same as DynamicObstaclePredictor._footprint_centers for one track."""
    x, y, vx, vy = track
    pts = [(x, y)]
    if math.hypot(vx, vy) >= min_speed:
        pts += [(x + vx * horizon * i / steps, y + vy * horizon * i / steps) for i in range(1, steps + 1)]
    return pts


def shadow_cost(traj, tracks, weight=30.0, radius=0.35):
    """Cost per rollout step spent with a footprint circle inside a shadow disc (the layer's 100-valued cells)."""
    if not tracks:
        return np.zeros(len(traj))
    pts = [p for t in tracks for p in shadow_points(t)]
    hit = np.zeros(traj.shape[:2], bool)
    for (px, py) in pts:
        for (bx, by) in FOOT_CIRCLES:
            cx = traj[:, :, 0] + bx * np.cos(traj[:, :, 2]) - by * np.sin(traj[:, :, 2])
            cy = traj[:, :, 1] + bx * np.sin(traj[:, :, 2]) + by * np.cos(traj[:, :, 2])
            hit |= np.hypot(cx - px, cy - py) < radius + FOOT_R
    return weight * hit.sum(axis=1) / traj.shape[1]


class Controller:
    """MPPI-lite: one noisy iteration around a warm-started nominal sequence."""

    def __init__(self, arm, seed, goal, weight=1.0):
        if arm not in ('none', 'shadow', 'ttc', 'cp', 'stop', 'vo'):
            raise ValueError(arm)
        self.arm, self.goal, self.weight = arm, goal, weight
        self.half_width = None          # corridor half width in m; None = open room
        self.extra_cost = None          # optional callable(traj (N,T,3)) -> (N,) added to every rollout's cost (static obstacles)
        self.rng = np.random.default_rng(seed)
        self.nom = np.zeros((STEPS, 2))
        if arm == 'vo':
            self.nom[:, 0] = V_MAX

    def _wall(self, tr):
        if self.half_width is None:
            return np.zeros(len(tr), bool)
        return (np.abs(tr[:, :, 1]) > self.half_width - 0.3).any(axis=1)

    def _goal_cost(self, tr):
        end = tr[:, -1]
        return 4.0 * np.hypot(end[:, 0] - self.goal[0], end[:, 1] - self.goal[1]) + 1.5 * np.abs(tr[:, :, 1]).mean(axis=1)

    def _reactive(self, state, tracks, tr, u):
        """stop: straight-ahead check, brake while predicted conflict within 2 s. vo: reject conflicting samples."""
        safe = (_gaps(tr, tracks) >= SAFE_GAP).all(axis=1) if tracks else np.ones(len(tr), bool)
        safe &= ~self._wall(tr)
        if self.arm == 'stop':
            ahead = rollouts(state, np.tile([V_MAX, 0.0], (1, STEPS, 1)))
            k = int(2.0 / DT)
            if tracks and (_gaps(ahead, tracks)[0, :k] < SAFE_GAP).any():
                return 0.0, 0.0
            heading = math.atan2(self.goal[1] - state[1], self.goal[0] - state[0])
            err = math.atan2(math.sin(heading - state[2]), math.cos(heading - state[2]))
            return V_MAX * max(0.0, math.cos(err)), float(np.clip(2.0 * err, -W_MAX, W_MAX))
        if not safe.any():
            self.nom[:, 0] = V_MAX
            return 0.0, 0.0
        cost = np.where(safe, self._goal_cost(tr), np.inf)
        seq = u[int(cost.argmin())]
        self.nom = np.vstack([seq[1:], seq[-1:]])
        return float(seq[0, 0]), float(seq[0, 1])

    def step(self, state, tracks, samples=300, lam=2.0):
        noise = self.rng.normal(0, 1, (samples, STEPS, 2)) * np.array([0.12, 0.5])
        noise[0] = 0
        u = self.nom + noise
        u[:, :, 0] = np.clip(u[:, :, 0], 0.0, V_MAX)
        u[:, :, 1] = np.clip(u[:, :, 1], -W_MAX, W_MAX)
        tr = rollouts(state, u)
        end = tr[:, -1]
        if self.arm in ('stop', 'vo'):
            return self._reactive(state, tracks, tr, u)
        cost = 4.0 * np.hypot(end[:, 0] - self.goal[0], end[:, 1] - self.goal[1]) + 1.5 * np.abs(tr[:, :, 1]).mean(axis=1)
        cost = cost + 1e3 * self._wall(tr)
        if self.extra_cost is not None:
            cost = cost + self.extra_cost(tr)
        if self.arm == 'ttc':
            cost = cost + self.weight * ttc_cost(tr, tracks)
        elif self.arm == 'cp':
            cost = cost + self.weight * cp_cost(tr, tracks)
        elif self.arm == 'shadow':
            cost = cost + self.weight * shadow_cost(tr, tracks)
        w = np.exp(-(cost - cost.min()) / lam)
        self.nom = (w[:, None, None] * u).sum(axis=0) / w.sum()
        first = self.nom[0].copy()
        self.nom = np.vstack([self.nom[1:], self.nom[-1:]])
        return float(first[0]), float(first[1])


def run_trial(arm, kind, seed, timeout=60.0, track_noise=(0.05, 0.05), weight=1.0):
    """One synthetic trial; returns the crossing_core.Score result plus arm, kind, seed."""
    trial = core.make_trial(kind, seed)
    ctl = Controller(arm, seed, trial['goal'], weight)
    nrng = np.random.default_rng(10_000 + seed)
    score = core.Score(trial['goal'])
    robot = [0.0, 0.0, 0.0]
    mover_t0, travelled = None, 0.0
    t, moved = 0.0, 0.0
    hx, hy = math.cos(trial['heading']), math.sin(trial['heading'])
    while t < timeout:
        d = None if mover_t0 is None else min(trial['speed'] * (t - mover_t0), trial['travel'])
        walking = d is not None and d < trial['travel']
        mover = (trial['start'][0] + hx * d, trial['start'][1] + hy * d) if d is not None else (50.0, 50.0)
        tracks = []
        if walking:
            tracks = [(mover[0] + nrng.normal(0, track_noise[0]), mover[1] + nrng.normal(0, track_noise[0]),
                       trial['speed'] * hx + nrng.normal(0, track_noise[1]),
                       trial['speed'] * hy + nrng.normal(0, track_noise[1]))]
        v, w = ctl.step(tuple(robot), tracks)
        robot[2] += w * DT
        robot[0] += v * math.cos(robot[2]) * DT
        robot[1] += v * math.sin(robot[2]) * DT
        t += DT
        moved = max(moved, math.hypot(robot[0], robot[1]))
        if mover_t0 is None and moved > 0.3:
            mover_t0 = t
        score.add(t, tuple(robot), mover, driving=v > 0.01 or abs(w) > 0.05)
        if score.reached_s is not None:
            break
    return dict(arm=arm, weight=weight, kind=kind, seed=seed, valid=mover_t0 is not None, **score.result(timeout))


def study(seeds=range(10), kinds=core.KINDS, arms=('none', 'shadow', 'ttc')):
    return [run_trial(a, k, s) for a in arms for k in kinds for s in seeds]


def verdict(rows):
    """The pre-written pass rule (overnight/rosnav.md): per arm versus 'none'."""
    def agg(arm):
        r = [x for x in rows if x['arm'] == arm and x['valid']]
        reached = [x for x in r if x['reached']]
        return dict(n=len(r), contacts=sum(x['moving_contacts'] for x in r), reached=len(reached),
                    mean_time=sum(x['time_s'] for x in reached) / len(reached) if reached else None)
    base = agg('none')
    out = {'none': base}
    for arm in ('shadow', 'ttc'):
        a = agg(arm)
        if base['contacts'] < 4:
            a['verdict'] = 'uninformative (arm none has < 4 moving contacts)'
        else:
            ok = (a['contacts'] <= 0.5 * base['contacts'] and a['reached'] >= base['reached'] - 2
                  and a['mean_time'] is not None and base['mean_time'] is not None
                  and a['mean_time'] <= 1.5 * base['mean_time'])
            a['verdict'] = 'pass' if ok else 'fail'
        out[arm] = a
    return out


def study2(seeds=range(10), weights=(0.5, 1.0, 2.0)):
    """v2 study: baselines stop and vo, critics at three weights. Rule in overnight/rosnav.md."""
    rows = []
    for k in core.KINDS:
        for s in seeds:
            for a in ('none', 'stop', 'vo'):
                rows.append(dict(run_trial(a, k, s), label=a))
            for a in ('shadow', 'ttc'):
                for w in weights:
                    rows.append(dict(run_trial(a, k, s, weight=w), label=f'{a}x{w}'))
    return rows


def verdict2(rows):
    def agg(label):
        r = [x for x in rows if x['label'] == label and x['valid']]
        ok = [x for x in r if x['reached']]
        return dict(n=len(r), contacts=sum(x['moving_contacts'] for x in r), reached=len(ok),
                    mean_time=round(sum(x['time_s'] for x in ok) / len(ok), 1) if ok else None)
    labels = sorted({x['label'] for x in rows})
    a = {l: agg(l) for l in labels}
    ref = min(('stop', 'vo'), key=lambda l: (a[l]['contacts'], a[l]['mean_time'] or 1e9))
    for l in labels:
        if l.startswith(('shadow', 'ttc')):
            r = a[ref]
            a[l]['verdict'] = ('pass' if a[l]['contacts'] <= r['contacts'] and a[l]['reached'] >= r['reached']
                               and a[l]['mean_time'] is not None and a[l]['mean_time'] <= 1.2 * r['mean_time']
                               else 'does not beat ' + ref)
    return ref, a


if __name__ == '__main__':
    import json
    import sys
    if sys.argv[1:] == ['v2']:
        ref, agg = verdict2(study2())
        print('reference baseline:', ref)
        print(json.dumps(agg, indent=1))
    else:
        rows = study()
        print(json.dumps(verdict(rows), indent=1))
        print(core.summarize([dict(r, arm=r['arm']) for r in rows]))
