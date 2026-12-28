#!/usr/bin/env python3
"""Pure helpers shared by SLAM pose bridges (no rclpy, numpy only).

hold_decision mirrors orb_slam3_occupancy_bridge.hold_decision and
quat_to_matrix mirrors its _quat_to_matrix. Quaternions are ROS order x, y, z, w.
"""
import math

import numpy as np


def hold_decision(now_s, last_rx_s, stale_after_s, max_hold_s):
    """'fresh' = tracker publishing, 'hold' = re-publish last correction,
    'expired' = lost too long, stop publishing on purpose."""
    if last_rx_s is None:
        return 'fresh'
    gap = now_s - last_rx_s
    if gap <= stale_after_s:
        return 'fresh'
    return 'hold' if gap <= max_hold_s else 'expired'


def quat_to_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n > 0.0:
        x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(R):
    """3x3 rotation -> (x, y, z, w), w >= 0."""
    R = np.asarray(R, dtype=float)
    t = np.trace(R)
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        w, x = 0.25 * s, (R[2, 1] - R[1, 2]) / s
        y, z = (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w, x = (R[2, 1] - R[1, 2]) / s, 0.25 * s
        y, z = (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w, x = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s
        y, z = 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w, x = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s
        y, z = (R[1, 2] + R[2, 1]) / s, 0.25 * s
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return x, y, z, w


def make_transform(translation, quat_xyzw):
    T = np.eye(4)
    T[:3, :3] = quat_to_matrix(*quat_xyzw)
    T[:3, 3] = translation
    return T


def invert_transform(T):
    Ti = np.eye(4)
    R = T[:3, :3]
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ T[:3, 3]
    return Ti


def transform_to_pose(T):
    """4x4 -> ((x, y, z), (qx, qy, qz, qw))."""
    return tuple(float(v) for v in T[:3, 3]), matrix_to_quat(T[:3, :3])


def yaw_of(T):
    return math.atan2(T[1, 0], T[0, 0])


def yaw_transform(yaw, x=0.0, y=0.0, z=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:3, 3] = (x, y, z)
    return T


UNKNOWN = -1
FREE = 0
OCCUPIED = 100


class LogOddsGrid:
    """Growable log-odds occupancy grid, integrated in bulk with numpy.

    Replaces the old per-point Python Bresenham + hard overwrite: a cell now needs
    repeated hits to become occupied and repeated misses to clear, so one noisy
    depth return neither sticks forever nor blocks free space. 0.0 = never seen.
    """

    def __init__(self, resolution: float, size_m: float,
                 l_hit: float = 0.85, l_miss: float = -0.4,
                 l_min: float = -4.0, l_max: float = 4.0,
                 occ_thresh: float = 1.0, free_thresh: float = -0.3):
        self.res = resolution
        n = int(math.ceil(size_m / resolution))
        self.l = np.zeros((n, n), dtype=np.float32)
        self.ox = None
        self.oy = None
        self.l_hit, self.l_miss = l_hit, l_miss
        self.l_min, self.l_max = l_min, l_max
        self.occ_thresh, self.free_thresh = occ_thresh, free_thresh

    def center_on(self, x: float, y: float) -> None:
        if self.ox is None:
            self.ox = x - self.l.shape[1] * self.res / 2.0
            self.oy = y - self.l.shape[0] * self.res / 2.0

    def ensure_bounds(self, xs: np.ndarray, ys: np.ndarray) -> None:
        if self.ox is None or xs.size == 0:
            return
        col = np.floor((xs - self.ox) / self.res).astype(np.int64)
        row = np.floor((ys - self.oy) / self.res).astype(np.int64)
        pad_l = max(0, -int(col.min()))
        pad_r = max(0, int(col.max()) - (self.l.shape[1] - 1))
        pad_b = max(0, -int(row.min()))
        pad_t = max(0, int(row.max()) - (self.l.shape[0] - 1))
        if pad_l or pad_r or pad_b or pad_t:
            self.l = np.pad(self.l, ((pad_b, pad_t), (pad_l, pad_r)), mode='constant')
            self.ox -= pad_l * self.res
            self.oy -= pad_b * self.res

    def _cells(self, xs, ys):
        col = np.floor((xs - self.ox) / self.res).astype(np.int64)
        row = np.floor((ys - self.oy) / self.res).astype(np.int64)
        return row, col

    def integrate(self, sx: float, sy: float,
                  free_xy: np.ndarray, occ_xy: np.ndarray) -> None:
        """Sensor at (sx, sy). free_xy: Nx2 ray endpoints that only clear space (floor
        hits); occ_xy: Mx2 endpoints that also mark the end cell occupied."""
        ends = np.vstack([free_xy, occ_xy]) if len(free_xy) + len(occ_xy) else None
        if ends is None:
            return
        self.ensure_bounds(np.append(ends[:, 0], sx), np.append(ends[:, 1], sy))
        d = np.hypot(ends[:, 0] - sx, ends[:, 1] - sy)
        n_steps = max(2, int(math.ceil(d.max() / self.res)))
        t = np.linspace(0.0, 1.0, n_steps, endpoint=False, dtype=np.float32)
        # every ray sampled at the same n_steps: cheap, and cells are de-duplicated
        # per frame below so over-sampling short rays does not double count.
        rx = sx + (ends[:, 0:1] - sx) * t[None, :]
        ry = sy + (ends[:, 1:2] - sy) * t[None, :]
        r, c = self._cells(rx.ravel(), ry.ravel())
        h, w = self.l.shape
        ok = (r >= 0) & (r < h) & (c >= 0) & (c < w)
        free_idx = np.unique(r[ok] * w + c[ok])
        if len(occ_xy):
            orr, occ = self._cells(occ_xy[:, 0], occ_xy[:, 1])
            ook = (orr >= 0) & (orr < h) & (occ >= 0) & (occ < w)
            occ_idx = np.unique(orr[ook] * w + occ[ook])
        else:
            occ_idx = np.empty(0, dtype=np.int64)
        free_idx = np.setdiff1d(free_idx, occ_idx, assume_unique=True)
        flat = self.l.reshape(-1)
        flat[free_idx] = np.clip(flat[free_idx] + self.l_miss, self.l_min, self.l_max)
        flat[occ_idx] = np.clip(flat[occ_idx] + self.l_hit, self.l_min, self.l_max)

    def to_occupancy(self) -> np.ndarray:
        out = np.full(self.l.shape, UNKNOWN, dtype=np.int8)
        out[self.l <= self.free_thresh] = FREE
        out[self.l >= self.occ_thresh] = OCCUPIED
        return out


def fit_ground_plane(pts_base: np.ndarray, near: float = 0.4, far: float = 3.0,
                     max_tilt_deg: float = 15.0, bin_m: float = 0.3):
    """Robust ground plane z = a*x + b*y + c in the base frame, or None.

    Takes the lowest point of each bin_m cell in front of the robot, then does a
    few trimmed least-squares passes so walls/obstacles do not drag the plane up.
    Heights measured from it make the floor read ~0 on a slope AND when the robot
    itself pitches on flat ground (a plain base-frame height gets one of the two wrong).
    """
    m = (pts_base[:, 0] > near) & (pts_base[:, 0] < far) & (np.abs(pts_base[:, 1]) < far)
    p = pts_base[m]
    if len(p) < 50:
        return None
    key = (np.floor(p[:, 0] / bin_m).astype(np.int64) * 100003
           + np.floor(p[:, 1] / bin_m).astype(np.int64))
    order = np.lexsort((p[:, 2], key))
    first = np.r_[True, key[order][1:] != key[order][:-1]]
    low = p[order][first]
    if len(low) < 8:
        return None
    sel = np.ones(len(low), bool)
    for _ in range(3):
        A = np.c_[low[sel, 0], low[sel, 1], np.ones(sel.sum())]
        coef, *_ = np.linalg.lstsq(A, low[sel, 2], rcond=None)
        res = low[:, 2] - (low[:, 0] * coef[0] + low[:, 1] * coef[1] + coef[2])
        sel = res < max(0.05, 1.5 * float(np.std(res[sel])))
        if sel.sum() < 6:
            return None
    if math.degrees(math.atan(math.hypot(coef[0], coef[1]))) > max_tilt_deg:
        return None
    return float(coef[0]), float(coef[1]), float(coef[2])


def split_by_height(pts_base: np.ndarray, min_h: float, max_h: float, plane=None):
    """pts_base: Nx3 in the (tilt-aware) base frame. Returns (floor_mask, band_mask).
    Below min_h = floor (clears space only); min_h..max_h = obstacle; above = ignored."""
    h = pts_base[:, 2]
    if plane is not None:
        h = h - (plane[0] * pts_base[:, 0] + plane[1] * pts_base[:, 1] + plane[2])
    return h <= min_h, (h > min_h) & (h < max_h)
