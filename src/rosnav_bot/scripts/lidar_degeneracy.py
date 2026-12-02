#!/usr/bin/env python3
"""Lidar scan-matching degeneracy detector (planar x, y, yaw), numpy only.

In a long straight corridor every wall normal is perpendicular to the corridor axis, so scan matching cannot observe
motion along the axis: the point-to-plane Hessian H = sum J^T J (J = [nx, ny, px*ny - py*nx]) is nearly singular.
The statistic is ln(kappa) of the 2x2 translation block of H (yaw is left out: its scale depends on range); the weakest
direction is the eigenvector of that block with the smallest eigenvalue. Idea follows the condition-number test of
DARE-SLAM (Degeneracy-Aware and Resilient Loop Closing, arXiv 2102.05117).

  analyse(points_xy) -> dict(log_kappa, weak_dir (unit xy), eig (lam_min, lam_max), n)
  is_degenerate(points_xy, thresh) -> bool
  python3 lidar_degeneracy.py score        # synthetic corridor vs open room, tuned on seeds 0-9, scored on 100-109

3D (Nx3 clouds, full 6-DoF point-to-plane Hessian, J = [n, p x n]):
  analyse3d(points_xyz) -> dict(log_kappa_t, log_kappa_r, weak_dir (unit xyz), eig_t, eig_r, n)
  python3 lidar_degeneracy.py score3d      # synthetic tunnel vs room (pass rule: overnight/degeneracy3d_rule.md)
The flag uses log_kappa_t (translation 3x3 block); log_kappa_r (rotation block) is reported only, its scale depends
on range. Axes that degrade: a straight tunnel loses the axis direction; flat open ground loses x and y (z stays).
"""
from __future__ import annotations

import sys

import numpy as np


def voxel(points, size=0.05):
    p = np.asarray(points, float)
    if len(p) == 0:
        return p
    k = np.floor(p / size).astype(np.int64)
    _, idx = np.unique(k, axis=0, return_index=True)
    return p[np.sort(idx)]


def normals(points, k=8):
    """Unit normals by PCA on the k nearest neighbours (brute force; fine for a few hundred points)."""
    n = len(points)
    out = np.zeros((n, 2))
    d2 = ((points[:, None, :] - points[None, :, :]) ** 2).sum(-1)
    nn = np.argsort(d2, axis=1)[:, :min(k, n)]
    for i in range(n):
        q = points[nn[i]]
        w, v = np.linalg.eigh(np.cov((q - q.mean(0)).T) + 1e-12 * np.eye(2))
        out[i] = v[:, 0]                      # smallest-variance direction = normal
    return out


def analyse(points_xy, voxel_size=0.05, k=8):
    p = voxel(points_xy, voxel_size)
    if len(p) < 6:
        return dict(log_kappa=float('inf'), weak_dir=np.array([1.0, 0.0]), eig=(0.0, 0.0), n=len(p))
    nrm = normals(p, k)
    J = np.column_stack([nrm[:, 0], nrm[:, 1], p[:, 0] * nrm[:, 1] - p[:, 1] * nrm[:, 0]])
    H = J.T @ J
    w, v = np.linalg.eigh(H[:2, :2])
    lam_min, lam_max = max(float(w[0]), 1e-12), float(w[1])
    return dict(log_kappa=float(np.log(lam_max / lam_min)), weak_dir=v[:, 0], eig=(lam_min, lam_max), n=len(p))


def is_degenerate(points_xy, thresh, **kw):
    return analyse(points_xy, **kw)['log_kappa'] > thresh


# ---------------------------------------------------------------- 3D (6-DoF)
def normals3d(points, k=10):
    """Unit normals by PCA on the k nearest neighbours (scipy cKDTree when available, else brute force)."""
    n = len(points)
    kk = min(k, n)
    try:
        from scipy.spatial import cKDTree
        nn = cKDTree(points).query(points, k=kk)[1].reshape(n, kk)
    except ImportError:
        nn = np.argsort(((points[:, None, :] - points[None, :, :]) ** 2).sum(-1), axis=1)[:, :kk]
    q = points[nn]                                               # (n,k,3)
    q = q - q.mean(1, keepdims=True)
    cov = np.einsum('nki,nkj->nij', q, q) / kk + 1e-12 * np.eye(3)
    return np.linalg.eigh(cov)[1][:, :, 0]                       # smallest-variance direction


def analyse3d(points_xyz, voxel_size=0.1, k=80):
    p = voxel(points_xyz, voxel_size)
    if len(p) < 10:
        return dict(log_kappa_t=float('inf'), log_kappa_r=float('inf'), weak_dir=np.array([1.0, 0.0, 0.0]),
                    eig_t=(0.0, 0.0), eig_r=(0.0, 0.0), n=len(p))
    nrm = normals3d(p, k)
    J = np.hstack([nrm, np.cross(p, nrm)])                       # (n,6): translation | rotation
    H = J.T @ J
    wt, vt = np.linalg.eigh(H[:3, :3])
    wr = np.linalg.eigvalsh(H[3:, 3:])
    lt, lr = max(float(wt[0]), 1e-12), max(float(wr[0]), 1e-12)
    return dict(log_kappa_t=float(np.log(max(float(wt[2]), 1e-12) / lt)), log_kappa_r=float(np.log(max(float(wr[2]), 1e-12) / lr)),
                weak_dir=vt[:, 0], eig_t=(lt, float(wt[2])), eig_r=(lr, float(wr[2])), n=len(p))


def is_degenerate3d(points_xyz, thresh, **kw):
    return analyse3d(points_xyz, **kw)['log_kappa_t'] > thresh


def _cast3d(origin, dirs, box, solids, max_r):
    """Nearest hit of rays against the inside of AABB `box` (lo, hi) and the outside of solid AABBs. Returns range."""
    lo, hi = np.asarray(box[0], float), np.asarray(box[1], float)
    with np.errstate(divide='ignore', invalid='ignore'):
        inv = 1.0 / dirs
        t1, t2 = (lo - origin) * inv, (hi - origin) * inv
        t_exit = np.where(dirs > 0, t2, t1)
        t_exit = np.where(np.isfinite(t_exit), t_exit, np.inf).min(1)
        best = t_exit.copy()
        for slo, shi in solids:
            a, b = (np.asarray(slo) - origin) * inv, (np.asarray(shi) - origin) * inv
            tn = np.minimum(a, b); tf = np.maximum(a, b)
            tn = np.where(np.isnan(tn), -np.inf, tn); tf = np.where(np.isnan(tf), np.inf, tf)
            t_in, t_out = tn.max(1), tf.min(1)
            hit = (t_in <= t_out) & (t_in > 0)
            best = np.where(hit, np.minimum(best, t_in), best)
    best = np.where(best < max_r, best, np.inf)
    return best


def _lidar3d(box, solids, pose, rng, n_az=360, elev_deg=np.linspace(-15, 15, 16), max_r=10.0, noise=0.01):
    """16-channel lidar at pose=(x, y, z, yaw); returns points in the SENSOR frame (Nx3)."""
    x, y, z, yaw = pose
    az = np.linspace(-np.pi, np.pi, n_az, endpoint=False)
    el = np.radians(elev_deg)
    A, E = np.meshgrid(az, el)
    dloc = np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1).reshape(-1, 3)   # sensor frame
    c, s_ = np.cos(yaw), np.sin(yaw)
    Rz = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
    dworld = dloc @ Rz.T
    r = _cast3d(np.array([x, y, z]), dworld, box, solids, max_r)
    m = np.isfinite(r)
    return dloc[m] * (r[m] + rng.normal(0, noise, m.sum()))[:, None]


def tunnel_frames3d(seed, n=40, length=30.0, width=1.5, height=2.5):
    """Straight tunnel along world x; returns [(points_sensor, yaw)]."""
    rng = np.random.default_rng(seed)
    box = ((-length / 2, -width / 2, 0.0), (length / 2, width / 2, height))
    out = []
    for _ in range(n):
        yaw = rng.uniform(-np.pi, np.pi)
        pose = (rng.uniform(-length / 2 + 11, length / 2 - 11), rng.uniform(-0.3, 0.3), 1.0, yaw)
        out.append((_lidar3d(box, [], pose, rng), yaw))
    return out


def room_frames3d(seed, n=40, size=6.0, height=3.0):
    rng = np.random.default_rng(seed)
    h = size / 2
    box = ((-h, -h, 0.0), (h, h, height))
    out = []
    for _ in range(n):
        solids = []
        for _b in range(int(rng.integers(0, 4))):
            cx, cy, sx = rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(0.3, 0.8)
            solids.append(((cx - sx, cy - sx, 0.0), (cx + sx, cy + sx, rng.uniform(0.6, 1.8))))
        pose = (rng.uniform(-h + 1.0, h - 1.0), rng.uniform(-h + 1.0, h - 1.0), 1.0, rng.uniform(-np.pi, np.pi))
        out.append(_lidar3d(box, solids, pose, rng))
    return out


def field_frames3d(seed, n=40):
    """Flat ground only (huge open field): ground plane z=0, sensor 1 m up, no walls in range."""
    rng = np.random.default_rng(seed)
    box = ((-1e4, -1e4, 0.0), (1e4, 1e4, 1e4))
    return [_lidar3d(box, [], (0.0, 0.0, 1.0, rng.uniform(-np.pi, np.pi)), rng) for _ in range(n)]


def score3d(k=80, held=range(200, 210)):
    """Run 2 of overnight/degeneracy3d_rule*.md: k chosen on tune seeds 0-9 (k=10 was run 1: FAIL), held-out seeds 200-209."""
    tune_t = np.array([analyse3d(f, k=k)['log_kappa_t'] for s in range(10) for f, _ in tunnel_frames3d(s)])
    tune_r = np.array([analyse3d(f, k=k)['log_kappa_t'] for s in range(10) for f in room_frames3d(s)])
    lo_t, hi_r = float(np.percentile(tune_t, 5)), float(np.percentile(tune_r, 95))
    T = float(np.exp((np.log(max(lo_t, 1e-9)) + np.log(max(hi_r, 1e-9))) / 2))
    print(f'tune (seeds 0-9): tunnel ln(kappa_t) p5={lo_t:.2f}, room p95={hi_r:.2f} -> T={T:.2f}')
    ht, hr, dirs = [], [], []
    for s in held:
        for f, yaw in tunnel_frames3d(s):
            a = analyse3d(f, k=k)
            ht.append(a['log_kappa_t'] > T)
            if a['log_kappa_t'] > T:         # world axis x seen from the sensor frame: Rz(-yaw) e_x
                axis = np.array([np.cos(-yaw), np.sin(-yaw), 0.0])
                dirs.append(np.degrees(np.arccos(min(1.0, abs(float(a['weak_dir'] @ axis))))))
        hr += [analyse3d(f, k=k)['log_kappa_t'] > T for f in room_frames3d(s)]
    ft, fr = float(np.mean(ht)), float(np.mean(hr))
    fd = float(np.mean(np.array(dirs) <= 10.0)) if dirs else 0.0
    ok = ft >= 0.90 and fd >= 0.90 and fr <= 0.05
    print(f'held-out (seeds {held.start}-{held.stop - 1}, k={k}): tunnel flagged {100 * ft:.1f}% (need >=90), weak dir within 10 deg {100 * fd:.1f}% '
          f'(need >=90), room flagged {100 * fr:.1f}% (need <=5) -> {"PASS" if ok else "FAIL"}')
    fld = [analyse3d(f, k=k) for f in field_frames3d(100, n=20)]
    wd = np.abs(np.array([a['weak_dir'] for a in fld])).mean(0)
    print(f'observation, flat field (not in the rule): flagged {100 * np.mean([a["log_kappa_t"] > T for a in fld]):.0f}%, '
          f'mean |weak dir| xyz = {np.round(wd, 2).tolist()}, mean ln kappa_t {np.mean([a["log_kappa_t"] for a in fld]):.2f}')
    print(f'rotation block ln kappa (observation): tunnel {np.mean([analyse3d(f, k=k)["log_kappa_r"] for f, _ in tunnel_frames3d(100, 10)]):.2f}, '
          f'room {np.mean([analyse3d(f, k=k)["log_kappa_r"] for f in room_frames3d(100, 10)]):.2f}')
    return ok


# ---------------------------------------------------------------- synthetic data
def _scan(segments, pose, rng, n_beams=360, max_r=10.0, noise=0.01):
    """Ray-cast 2D line segments (list of (x1,y1,x2,y2)) from pose=(x,y,th); returns points in the sensor frame."""
    x, y, th = pose
    ang = th + np.linspace(-np.pi, np.pi, n_beams, endpoint=False)
    d = np.stack([np.cos(ang), np.sin(ang)], 1)
    best = np.full(n_beams, np.inf)
    for x1, y1, x2, y2 in segments:
        e = np.array([x2 - x1, y2 - y1])
        den = d[:, 0] * (-e[1]) - d[:, 1] * (-e[0])
        ok = np.abs(den) > 1e-9
        t = np.full(n_beams, np.inf); u = np.full(n_beams, -1.0)
        dx, dy = x1 - x, y1 - y
        t[ok] = (dx * (-e[1]) - dy * (-e[0])) / den[ok]
        u[ok] = (d[ok, 0] * dy - d[ok, 1] * dx) / den[ok]
        hit = ok & (t > 0) & (u >= 0) & (u <= 1)
        best[hit] = np.minimum(best[hit], t[hit])
    m = best < max_r
    r = best[m] + rng.normal(0, noise, m.sum())
    a = ang[m] - th
    return np.stack([r * np.cos(a), r * np.sin(a)], 1)


def corridor_frames(seed, n=40, length=30.0, width=1.5, with_heading=False):
    rng = np.random.default_rng(seed)
    segs = [(-length / 2, width / 2, length / 2, width / 2), (-length / 2, -width / 2, length / 2, -width / 2)]
    out = []
    for _ in range(n):
        pose = (rng.uniform(-length / 2 + 11, length / 2 - 11), rng.uniform(-0.4, 0.4), rng.uniform(-np.pi, np.pi))
        out.append((_scan(segs, pose, rng), pose[2]) if with_heading else _scan(segs, pose, rng))
    return out


def open_frames(seed, n=40, size=6.0):
    rng = np.random.default_rng(seed)
    h = size / 2
    out = []
    for _ in range(n):
        segs = [(-h, -h, h, -h), (h, -h, h, h), (h, h, -h, h), (-h, h, -h, -h)]
        for _b in range(int(rng.integers(0, 4))):
            cx, cy, s = rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(0.3, 0.8)
            segs += [(cx - s, cy - s, cx + s, cy - s), (cx + s, cy - s, cx + s, cy + s),
                     (cx + s, cy + s, cx - s, cy + s), (cx - s, cy + s, cx - s, cy - s)]
        pose = (rng.uniform(-h + 1.0, h - 1.0), rng.uniform(-h + 1.0, h - 1.0), rng.uniform(-np.pi, np.pi))
        out.append(_scan(segs, pose, rng))
    return out


def _stats(frames):
    return [analyse(f) for f in frames]


def score():
    tune_c = np.array([a['log_kappa'] for s in range(10) for a in _stats(corridor_frames(s))])
    tune_o = np.array([a['log_kappa'] for s in range(10) for a in _stats(open_frames(s))])
    lo_c, hi_o = float(np.percentile(tune_c, 5)), float(np.percentile(tune_o, 95))
    T = float(np.exp((np.log(max(lo_c, 1e-9)) + np.log(max(hi_o, 1e-9))) / 2))     # geometric mean of the two
    print(f'tune (seeds 0-9): corridor ln(kappa) p5={lo_c:.2f}, open p95={hi_o:.2f} -> T={T:.2f}')
    hc, ho, dirs = [], [], []
    for s in range(100, 110):
        for f, th in corridor_frames(s, with_heading=True):
            a = analyse(f)
            hc.append(a['log_kappa'] > T)
            if a['log_kappa'] > T:   # points are in the sensor frame: the world corridor axis (x) is at angle -th there
                axis = np.array([np.cos(-th), np.sin(-th)])
                dirs.append(np.degrees(np.arccos(min(1.0, abs(float(a['weak_dir'] @ axis))))))
        ho += [a['log_kappa'] > T for a in _stats(open_frames(s))]
    fc, fo = float(np.mean(hc)), float(np.mean(ho))
    fd = float(np.mean(np.array(dirs) <= 10.0)) if dirs else 0.0
    ok = fc >= 0.90 and fo <= 0.05 and fd >= 0.90
    print(f'held-out (seeds 100-109): corridor flagged {100 * fc:.1f}% (need >=90), open flagged {100 * fo:.1f}% '
          f'(need <=5), weak dir within 10 deg {100 * fd:.1f}% of flagged corridor frames (need >=90) -> '
          f'{"PASS" if ok else "FAIL"}')
    return ok


if __name__ == '__main__':
    if 'score3d' in sys.argv:
        sys.exit(0 if score3d() else 1)
    if 'score' in sys.argv:
        sys.exit(0 if score() else 1)
    print(__doc__)
