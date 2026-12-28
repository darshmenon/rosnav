#!/usr/bin/env python3
"""Offline trajectory error evaluation (pure numpy, no ROS).

Loads an estimated and a reference trajectory (TUM text "t x y z qx qy qz qw",
or CSV "t,x,y,z,qx,qy,qz,qw", or CSV "t,x,y,yaw"), associates poses by
timestamp, aligns with a Umeyama fit (rigid, rigid+scale, or planar
yaw+translation), then reports ATE, RPE and a drift-vs-distance table.

    python3 traj_eval.py est.txt gt.txt --max-diff 0.02 --align se3 \
        --delta 1.0 --json out.json
"""
import argparse
import json
import logging
import sys

import numpy as np

log = logging.getLogger('traj_eval')


class TrajError(Exception):
    """Recoverable, user-facing problem with input data."""


# ----------------------------------------------------------------- loading
def _quat_to_rot(q):
    """q = (qx, qy, qz, qw) -> 3x3 rotation matrix."""
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _yaw_to_rot(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def load_trajectory(path):
    """Return (stamps[N], positions[N,3], rotations[N,3,3]) sorted by time."""
    rows = []
    try:
        with open(path) as f:
            for ln, line in enumerate(f, 1):
                s = line.strip()
                if not s or s.startswith('#'):
                    continue
                try:
                    vals = [float(v) for v in s.replace(',', ' ').split()]
                except ValueError:
                    if not rows:      # header line
                        log.debug('%s:%d skipped header %r', path, ln, s)
                        continue
                    log.warning('%s:%d unparsable, skipped', path, ln)
                    continue
                rows.append((ln, vals))
    except OSError as e:
        raise TrajError(f'cannot read {path}: {e}')
    if not rows:
        raise TrajError(f'{path}: no data rows')
    n = len(rows[0][1])
    if n not in (4, 8):
        raise TrajError(f'{path}: expected 4 (t x y yaw) or 8 '
                        f'(t x y z qx qy qz qw) columns, got {n}')
    good = [v for _, v in rows if len(v) == n]
    if len(good) != len(rows):
        log.warning('%s: dropped %d rows with wrong column count',
                    path, len(rows) - len(good))
    a = np.array(good)
    a = a[np.argsort(a[:, 0], kind='stable')]
    t = a[:, 0]
    if n == 8:
        pos = a[:, 1:4]
        rot = np.array([_quat_to_rot(q) if np.linalg.norm(q) > 1e-9
                        else np.eye(3) for q in a[:, 4:8]])
    else:
        pos = np.column_stack([a[:, 1], a[:, 2], np.zeros(len(a))])
        rot = np.array([_yaw_to_rot(y) for y in a[:, 3]])
    log.info('loaded %s: %d poses, %.2fs span', path, len(t), t[-1] - t[0])
    return t, pos, rot


# --------------------------------------------------------------- association
def associate(t_est, t_ref, max_diff=0.02, offset=0.0):
    """Greedy one-to-one nearest-time matching. Returns (idx_est, idx_ref)."""
    cands = []
    for i, te in enumerate(t_est):
        j = int(np.argmin(np.abs(t_ref - (te + offset))))
        d = abs(t_ref[j] - (te + offset))
        if d <= max_diff:
            cands.append((d, i, j))
    cands.sort()
    used_i, used_j, out = set(), set(), []
    for d, i, j in cands:
        if i in used_i or j in used_j:
            continue
        used_i.add(i)
        used_j.add(j)
        out.append((i, j))
    out.sort()
    log.info('associated %d/%d est poses (max_diff=%.3f, offset=%.3f)',
             len(out), len(t_est), max_diff, offset)
    if not out:
        return np.array([], int), np.array([], int)
    ie, ir = zip(*out)
    return np.array(ie), np.array(ir)


# ---------------------------------------------------------------- alignment
def umeyama(src, dst, with_scale=False):
    """Least squares s,R,t with dst ~ s*R@src + t (Umeyama 1991)."""
    n = len(src)
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    cov = xd.T @ xs / n
    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(src.shape[1])
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[-1, -1] = -1
    R = U @ S @ Vt
    var_s = (xs ** 2).sum() / n
    s = float((D * np.diag(S)).sum() / var_s) if with_scale and var_s > 0 else 1.0
    t = mu_d - s * R @ mu_s
    return s, R, t


def align_yaw(src, dst):
    """Yaw about z + 3D translation only (planar robots)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = (src - mu_s)[:, :2], (dst - mu_d)[:, :2]
    H = xs.T @ xd
    yaw = float(np.arctan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1]))
    R = _yaw_to_rot(yaw)
    return 1.0, R, mu_d - R @ mu_s


def align(est_pos, ref_pos, mode='se3'):
    """mode: none | se3 | sim3 | yaw. Returns (s, R, t)."""
    if mode == 'none':
        return 1.0, np.eye(3), np.zeros(3)
    if mode == 'yaw':
        return align_yaw(est_pos, ref_pos)
    if mode in ('se3', 'sim3'):
        return umeyama(est_pos, ref_pos, with_scale=(mode == 'sim3'))
    raise TrajError(f'unknown align mode {mode!r}')


# ------------------------------------------------------------------- metrics
def _stats(e):
    e = np.asarray(e, float)
    if e.size == 0:
        return dict(rmse=None, mean=None, median=None, std=None, max=None)
    return dict(rmse=float(np.sqrt((e ** 2).mean())), mean=float(e.mean()),
                median=float(np.median(e)), std=float(e.std()),
                max=float(e.max()))


def ate(est_aligned, ref):
    return _stats(np.linalg.norm(est_aligned - ref, axis=1))


def _rot_angle(R):
    skew = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return float(np.arctan2(np.linalg.norm(skew) / 2, (np.trace(R) - 1) / 2))


def rpe(est_pos, est_rot, ref_pos, ref_rot, delta=1.0, unit='m'):
    """Relative pose error. unit 'm' = delta metres of reference path,
    'f' = delta frames. Returns dict with trans/rot stats and pair count."""
    n = len(ref_pos)
    seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(ref_pos, axis=0), axis=1))]
    pairs = []
    if unit == 'f':
        k = max(1, int(round(delta)))
        pairs = [(i, i + k) for i in range(n - k)]
    else:
        j = 0
        for i in range(n):
            if j < i + 1:
                j = i + 1
            while j < n and seg[j] - seg[i] < delta:
                j += 1
            if j >= n:
                break
            pairs.append((i, j))
    if not pairs:
        log.warning('RPE: no pairs for delta=%s%s', delta, unit)
        return dict(trans=_stats([]), rot=_stats([]), n_pairs=0,
                    delta=delta, unit=unit)
    et, er = [], []
    for i, j in pairs:
        dr = ref_rot[i].T @ (ref_pos[j] - ref_pos[i])
        de = est_rot[i].T @ (est_pos[j] - est_pos[i])
        et.append(np.linalg.norm(de - dr))
        Rr = ref_rot[i].T @ ref_rot[j]
        Re = est_rot[i].T @ est_rot[j]
        er.append(np.degrees(_rot_angle(Rr.T @ Re)))
    return dict(trans=_stats(et), rot=_stats(er), n_pairs=len(pairs),
                delta=delta, unit=unit)


def drift_report(est_aligned, ref, n_seg=5):
    """Position error vs distance travelled along the reference path."""
    dist = np.r_[0, np.cumsum(np.linalg.norm(np.diff(ref, axis=0), axis=1))]
    total = float(dist[-1])
    err = np.linalg.norm(est_aligned - ref, axis=1)
    out = []
    if total <= 0:
        return dict(total_m=total, segments=out, drift_pct=None)
    edges = np.linspace(0, total, n_seg + 1)
    for a, b in zip(edges[:-1], edges[1:]):
        m = (dist >= a) & (dist <= b)
        if not m.any():
            continue
        out.append(dict(from_m=float(a), to_m=float(b), n=int(m.sum()),
                        mean_err=float(err[m].mean()),
                        max_err=float(err[m].max())))
    # drift rate: slope of error vs distance (percent)
    slope = float(np.polyfit(dist, err, 1)[0]) * 100 if len(dist) > 1 else None
    return dict(total_m=total, segments=out, drift_pct=slope)


# ------------------------------------------------------------------ pipeline
def evaluate(est, ref, max_diff=0.02, offset=0.0, align_mode='se3',
             delta=1.0, delta_unit='m', n_seg=5, min_poses=3):
    """est/ref are tuples from load_trajectory. Returns result dict."""
    ie, ir = associate(est[0], ref[0], max_diff, offset)
    if len(ie) < min_poses:
        raise TrajError(f'only {len(ie)} associated poses '
                        f'(need >= {min_poses}); check timestamps / max_diff')
    ep, er_ = est[1][ie], est[2][ie]
    rp, rr = ref[1][ir], ref[2][ir]
    s, R, t = align(ep, rp, align_mode)
    ep_a = (s * (R @ ep.T)).T + t
    er_a = np.array([R @ r for r in er_])
    log.info('align=%s scale=%.4f', align_mode, s)
    res = dict(n_poses=int(len(ie)), align=align_mode, scale=float(s),
               translation=t.tolist(),
               yaw_deg=float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))),
               ate=ate(ep_a, rp),
               # scale-corrected est lengths do not apply to rotations
               rpe=rpe(ep_a, er_a, rp, rr, delta, delta_unit),
               drift=drift_report(ep_a, rp, n_seg))
    log.info('ATE rmse=%.4f max=%.4f', res['ate']['rmse'], res['ate']['max'])
    return res


def format_table(r):
    f = lambda v: '   n/a' if v is None else f'{v:8.4f}'
    L = [f"poses {r['n_poses']}  align {r['align']}  scale {r['scale']:.4f}"
         f"  yaw {r['yaw_deg']:.2f} deg",
         '            rmse     mean      max',
         f"ATE  m   {f(r['ate']['rmse'])} {f(r['ate']['mean'])} {f(r['ate']['max'])}"]
    p = r['rpe']
    L.append(f"RPE  m   {f(p['trans']['rmse'])} {f(p['trans']['mean'])} "
             f"{f(p['trans']['max'])}  (delta {p['delta']}{p['unit']}, "
             f"{p['n_pairs']} pairs)")
    L.append(f"RPE  deg {f(p['rot']['rmse'])} {f(p['rot']['mean'])} "
             f"{f(p['rot']['max'])}")
    d = r['drift']
    dp = d['drift_pct']
    L.append(f"drift: path {d['total_m']:.2f} m, slope "
             f"{'n/a' if dp is None else f'{dp:.2f} %'}")
    for sg in d['segments']:
        L.append(f"  {sg['from_m']:7.2f}-{sg['to_m']:7.2f} m  "
                 f"mean {sg['mean_err']:.4f}  max {sg['max_err']:.4f}")
    return '\n'.join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('est')
    ap.add_argument('ref')
    ap.add_argument('--max-diff', type=float, default=0.02)
    ap.add_argument('--offset', type=float, default=0.0,
                    help='seconds added to est stamps before matching')
    ap.add_argument('--align', default='se3',
                    choices=['none', 'se3', 'sim3', 'yaw'])
    ap.add_argument('--delta', type=float, default=1.0)
    ap.add_argument('--delta-unit', default='m', choices=['m', 'f'])
    ap.add_argument('--segments', type=int, default=5)
    ap.add_argument('--json', help='write JSON result to this path')
    ap.add_argument('-v', '--verbose', action='store_true')
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO,
                        format='[traj_eval] %(levelname)s %(message)s')
    try:
        res = evaluate(load_trajectory(a.est), load_trajectory(a.ref),
                       a.max_diff, a.offset, a.align, a.delta,
                       a.delta_unit, a.segments)
    except TrajError as e:
        log.error('%s', e)
        return 2
    print(format_table(res))
    if a.json:
        try:
            with open(a.json, 'w') as f:
                json.dump(res, f, indent=2)
            log.info('wrote %s', a.json)
        except OSError as e:
            log.error('cannot write %s: %s', a.json, e)
            return 3
    return 0


if __name__ == '__main__':
    sys.exit(main())
