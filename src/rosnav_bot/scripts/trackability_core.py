"""Trackability map: where in the world does the camera keep (or lose) its visual features?

A visual SLAM loses track on blank walls, long corridors and blur. Nav2 does not know that: its costmap
only knows about obstacles. This keeps a world-fixed grid of "how well did the camera track here", filled
in while the robot drives (each frame paints the wedge the camera was looking at), so the robot can

  * slow down before it enters a place where it lost tracking last time (`speed_scale`),
  * prefer a route / frontier through well-tracked space (`path_risk`),
  * publish the map for RViz (`to_occupancy`: 0 = well tracked, 100 = tracking lost).

Pure numpy, no ROS. Score per frame is 1.0 (tracking OK) .. 0.0 (LOST); see `frame_score`.
Related work found 2026-12-25: perception-aware UAV exploration (feature quality in frontier selection);
no Nav2 layer / speed filter doing this was found, novelty is not proven.
"""
import math

import numpy as np


def frame_score(state, n_kp=0, kp_ok=150):
    """OK/WEAK/LOST (+ keypoint count) -> 0..1. WEAK is graded by how many keypoints the frame had."""
    if state == 'OK':
        return 1.0
    if state == 'LOST':
        return 0.0
    if state == 'WEAK':
        return float(np.clip(0.2 + 0.5 * n_kp / max(kp_ok, 1), 0.2, 0.7))
    return None            # INIT or unknown: learn nothing


class TrackabilityGrid:
    def __init__(self, size_m=80.0, resolution=0.25, alpha=0.35, heading_bins=1):
        self.res = float(resolution)
        self.n = int(round(size_m / resolution))
        self.half = self.n * self.res / 2.0
        self.alpha = float(alpha)
        self.score = np.full((self.n, self.n), np.nan, dtype=np.float32)   # NaN = never seen
        # heading_bins > 1: also keep a score per camera heading, because a blank wall is blank only from the
        # side you look at it from. `score` stays the all-headings aggregate (unchanged behaviour); the per-heading
        # grid is used by value()/risk() only when a heading is given and that heading was seen there.
        self.bins = max(1, int(heading_bins))
        self.bscore = (np.full((self.bins, self.n, self.n), np.nan, dtype=np.float32) if self.bins > 1 else None)

    def _bin(self, yaw):
        return int(((yaw + math.pi) % (2 * math.pi)) / (2 * math.pi) * self.bins) % self.bins

    def _cell(self, x, y):
        return int((y + self.half) / self.res), int((x + self.half) / self.res)

    def update(self, x, y, yaw, score, reach=3.0, fov=math.radians(90), near=0.4, occupancy=None):
        """Blend `score` into the cells of the camera wedge ahead of (x, y, yaw). Returns cells touched.

        occupancy=(data, res, ox, oy) of the SLAM map: cells behind an occupied cell (a wall) on the line of sight are
        skipped, so tracking quality is not painted onto the other side of a wall.
        """
        if score is None:
            return 0
        r = int(reach / self.res) + 1
        row0, col0 = self._cell(x, y)
        rows = np.arange(max(row0 - r, 0), min(row0 + r + 1, self.n))
        cols = np.arange(max(col0 - r, 0), min(col0 + r + 1, self.n))
        if rows.size == 0 or cols.size == 0:
            return 0
        cy = (rows[:, None] + 0.5) * self.res - self.half
        cx = (cols[None, :] + 0.5) * self.res - self.half
        dx, dy = cx - x, cy - y
        dist = np.hypot(dx, dy)
        dang = np.abs((np.arctan2(dy, dx) - yaw + math.pi) % (2 * math.pi) - math.pi)
        inside = (dist >= near) & (dist <= reach) & (dang <= fov / 2)
        if occupancy is not None:
            for i, j in zip(*np.nonzero(inside)):
                if _blocked(occupancy, x, y, cx[0, j], cy[i, 0]):
                    inside[i, j] = False
        sub = self.score[np.ix_(rows, cols)]
        new = np.where(np.isnan(sub), score, (1 - self.alpha) * sub + self.alpha * score)
        self.score[np.ix_(rows, cols)] = np.where(inside, new, sub)
        if self.bscore is not None:
            b = self._bin(yaw)
            bsub = self.bscore[b][np.ix_(rows, cols)]
            bnew = np.where(np.isnan(bsub), score, (1 - self.alpha) * bsub + self.alpha * score)
            self.bscore[b][np.ix_(rows, cols)] = np.where(inside, bnew, bsub)
        return int(inside.sum())

    def value(self, x, y, yaw=None):
        """0..1 trackability at a point, NaN if unseen or outside the grid. With `yaw` (and heading_bins > 1)
        the score for that look direction if it was seen there, else the all-headings aggregate."""
        row, col = self._cell(x, y)
        if 0 <= row < self.n and 0 <= col < self.n:
            if yaw is not None and self.bscore is not None:
                v = float(self.bscore[self._bin(yaw), row, col])
                if not math.isnan(v):
                    return v
            return float(self.score[row, col])
        return float('nan')

    def risk(self, x, y, unknown=0.0, yaw=None):
        v = self.value(x, y, yaw)
        return unknown if math.isnan(v) else 1.0 - v

    def speed_scale(self, x, y, yaw, look=1.5, floor=0.35):
        """Fraction of normal speed (floor..1): the worst risk on the 1.5 m ahead, so it slows BEFORE the patch."""
        worst = max(self.risk(x + math.cos(yaw) * d, y + math.sin(yaw) * d, yaw=yaw) for d in np.arange(0.0, look + 1e-9, self.res))
        return float(1.0 - (1.0 - floor) * worst)

    def path_risk(self, pts, step=None):
        """Mean risk along a polyline [(x, y), ...]; unseen cells count as 0 risk (no evidence)."""
        step = step or self.res
        total, count = 0.0, 0
        for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
            k = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
            seg_yaw = math.atan2(y1 - y0, x1 - x0)
            for i in range(k):
                t = i / k
                total += self.risk(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, yaw=seg_yaw)
                count += 1
        return total / count if count else 0.0

    def to_occupancy(self):
        """int8 grid for nav_msgs/OccupancyGrid: -1 unseen, 0 well tracked .. 100 lost."""
        out = np.full(self.score.shape, -1, dtype=np.int8)
        seen = ~np.isnan(self.score)
        out[seen] = np.round((1.0 - self.score[seen]) * 100).astype(np.int8)
        return out


def _blocked(occupancy, x0, y0, x1, y1, step=None):
    """True if an occupied cell (>= 65) lies on the segment (x0, y0) -> (x1, y1) of the map `occupancy`."""
    data, res, ox, oy = occupancy
    step = step or res
    n = max(int(math.hypot(x1 - x0, y1 - y0) / step), 1)
    h, w = np.asarray(data).shape
    for k in range(1, n):                      # skip the robot's own cell, stop before the target cell
        t = k / n
        c, r = int((x0 + (x1 - x0) * t - ox) / res), int((y0 + (y1 - y0) * t - oy) / res)
        if 0 <= r < h and 0 <= c < w and data[r, c] >= 65:
            return True
    return False


def occupancy_risk(data, res, ox, oy, x, y, radius=1.0):
    """Mean tracking risk (0..1) of the SEEN cells within `radius` of (x, y) in a published /trackability grid.

    `data` is the int8 grid (-1 unseen, 0 tracked .. 100 lost). Unseen = no evidence = 0 risk.
    """
    d = np.asarray(data)
    r = max(int(radius / res), 0)
    c, rw = int((x - ox) / res), int((y - oy) / res)
    if c + r < 0 or rw + r < 0 or c - r >= d.shape[1] or rw - r >= d.shape[0]:
        return 0.0                              # window entirely off the grid (a negative slice stop would wrap)
    win = d[max(rw - r, 0):rw + r + 1, max(c - r, 0):c + r + 1]
    seen = win[win >= 0]
    return float(seen.mean() / 100.0) if seen.size else 0.0


def snap_to_free(data, res, ox, oy, x, y, max_dist=1.5, free_below=1, keepout_cells=2):
    """Nearest cell centre to (x, y) that is free (value < `free_below`... i.e. 0) with `keepout_cells` clear around it.

    `data` is a costmap/occupancy grid (-1 unknown, 0 free, >0 cost/occupied). Returns (x, y) or None.
    Used so a clicked point on a wall or in an inflated cell becomes a goal Nav2 will accept.
    """
    d = np.asarray(data)
    h, w = d.shape
    c0, r0 = int((x - ox) / res), int((y - oy) / res)
    m = int(max_dist / res)
    best, bd = None, None
    for r in range(max(r0 - m, keepout_cells), min(r0 + m + 1, h - keepout_cells)):
        for c in range(max(c0 - m, keepout_cells), min(c0 + m + 1, w - keepout_cells)):
            dist = math.hypot(r - r0, c - c0) * res
            if dist > max_dist or (bd is not None and dist >= bd):
                continue
            k = d[r - keepout_cells:r + keepout_cells + 1, c - keepout_cells:c + keepout_cells + 1]
            if (k < free_below).all() and (k >= 0).all():
                best, bd = (r, c), dist
    if best is None:
        return None
    return ox + (best[1] + 0.5) * res, oy + (best[0] + 0.5) * res


def track_summary(values, times=None, lost_below=0.25):
    """Summary of a /track_quality series (1 OK, 0.5 WEAK, 0 LOST): for the lidar-vs-camera table.

    tracked_pct: share of samples with quality >= 0.99; lost_pct: share below `lost_below`;
    lost_events: separate entries into LOST (a run of LOST samples counts once);
    longest_lost_s: longest LOST run in seconds (needs `times`, else in samples).
    """
    v = np.asarray(values, dtype=float)
    if v.size == 0:
        return None
    lost = v < lost_below
    starts = np.flatnonzero(lost & ~np.r_[False, lost[:-1]])
    longest, run = 0.0, 0
    t = None if times is None else np.asarray(times, dtype=float)
    i = 0
    while i < len(lost):
        if lost[i]:
            j = i
            while j + 1 < len(lost) and lost[j + 1]:
                j += 1
            run = (t[j] - t[i]) if t is not None else (j - i + 1)
            longest = max(longest, run)
            i = j + 1
        else:
            i += 1
    return {'samples': int(v.size), 'tracked_pct': float((v >= 0.99).mean() * 100),
            'lost_pct': float(lost.mean() * 100), 'lost_events': int(starts.size), 'longest_lost': float(longest)}
