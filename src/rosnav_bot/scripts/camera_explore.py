"""Exploration helpers for a narrow-FOV camera robot (pure Python/numpy, no ROS).

Two ideas, both off by default in frontier_explorer.py:

1. best_goal_yaw  - the explorer used to send every goal with identity orientation, so a 90 deg camera arrived
   looking wherever the path happened to end. Here the heading at the goal is chosen to look at the most unknown
   space (occlusion-aware cone cast), and a short sweep is only requested when that view is poor.

2. TrackQualityMap - a grid that remembers how well visual tracking worked at each place AND heading
   (exponential moving average of OK=1 / WEAK=0.5 / LOST=0 fed from feature_track_viz). A frontier whose
   straight approach crosses cells where the camera was blind gets a score penalty. It is learned online
   from the robot's own tracker output, needs no SLAM-backend access, and so works with any visual SLAM.
"""
import math

import numpy as np

N_HEADING_BINS = 8


def best_goal_yaw(gain_of_heading, n_headings=16, approach_yaw=None, min_gain_to_prefer=1e-9):
    """Pick the heading with the largest information gain.

    gain_of_heading(yaw) -> float is supplied by the caller (frontier_explorer's occlusion-aware cone cast).
    Returns (yaw, gain_at_best, gain_at_approach). Ties go to the approach heading, so a goal with nothing
    to look at keeps the heading the robot arrives with and no useless final rotation is requested.
    """
    yaws = [-math.pi + 2 * math.pi * i / n_headings for i in range(n_headings)]
    gains = [float(gain_of_heading(y)) for y in yaws]
    g_app = float(gain_of_heading(approach_yaw)) if approach_yaw is not None else 0.0
    k = int(np.argmax(gains))
    if approach_yaw is not None and gains[k] <= g_app + min_gain_to_prefer:
        return float(approach_yaw), g_app, g_app
    return yaws[k], gains[k], g_app


def needs_sweep(gain_at_best, threshold):
    """Arrival sweep only when even the best heading shows little unknown space."""
    return gain_at_best < threshold


def yaw_to_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class TrackQualityMap:
    """EMA of tracking quality per (cell, heading bin). Unseen = neutral (not blind)."""

    def __init__(self, cell=0.5, alpha=0.3, bins=N_HEADING_BINS):
        self.cell, self.alpha, self.bins = float(cell), float(alpha), int(bins)
        self.q = {}                      # (ix, iy, b) -> quality in [0, 1]

    def _key(self, x, y, yaw):
        b = int(((yaw + math.pi) / (2 * math.pi)) * self.bins) % self.bins
        return (int(math.floor(x / self.cell)), int(math.floor(y / self.cell)), b)

    def update(self, x, y, yaw, quality):
        k = self._key(x, y, yaw)
        old = self.q.get(k)
        self.q[k] = quality if old is None else (1 - self.alpha) * old + self.alpha * quality

    def blindness(self, x, y, yaw):
        """0 = tracked well (or never visited), 1 = tracking was lost here at this heading."""
        v = self.q.get(self._key(x, y, yaw))
        return 0.0 if v is None else 1.0 - v

    def path_blindness(self, p0, p1, samples=10):
        """Mean blindness along the straight approach p0 -> p1, looking along the direction of travel."""
        yaw = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        vals = [self.blindness(p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t, yaw)
                for t in np.linspace(0.0, 1.0, max(2, samples))]
        return float(np.mean(vals))

    def decay_toward_neutral(self, rate=0.02):
        """Slowly forget (blank walls do not stay blank forever: lighting, new objects)."""
        for k in list(self.q):
            self.q[k] = self.q[k] + (1.0 - self.q[k]) * rate
            if self.q[k] > 0.995:
                del self.q[k]


def blind_penalty(weight, p_blind):
    """Score units to subtract from a frontier whose approach is predicted blind."""
    return float(weight) * float(p_blind)


STATE_QUALITY = {'OK': 1.0, 'WEAK': 0.5, 'LOST': 0.0}
