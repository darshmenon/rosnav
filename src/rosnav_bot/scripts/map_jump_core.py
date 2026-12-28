"""Detect a sudden map->odom shift (SLAM loop closure / relocalisation jump). Pure python, no ROS.

A healthy SLAM moves map->odom slowly. Camera-only RTAB-Map in the cafe jumped it by 4 m and 180 deg in one step
and the map got doubled walls; goals and remembered targets stored in the map frame are wrong after that.

The jump is measured where the ROBOT is (`ref` = its odom position), not at the odom origin: a 2 deg correction
20 m from the origin moves the robot 0.7 m although the origin barely moves.
"""
import math


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _apply(x, y, yaw, p):
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * p[0] - s * p[1], y + s * p[0] + c * p[1]


class JumpDetector:
    def __init__(self, trans_m=0.3, rot_deg=10.0):
        self.trans_m, self.rot = trans_m, math.radians(rot_deg)
        self.last = None            # (t, x, y, yaw)
        self.count = 0
        self.last_event_t = None

    def update(self, t, x, y, yaw, ref=(0.0, 0.0)):
        """Feed one map->odom sample (+ the robot's odom position `ref`).

        Returns {'t', 'trans_m', 'rot_deg', 'count'} when it jumped, else None. trans_m is how far the map-frame
        position of `ref` moved between the two samples. Samples after a jump are compared with the new pose, so a
        step is reported once.
        """
        prev, self.last = self.last, (t, x, y, yaw)
        if prev is None:
            return None
        a, b = _apply(prev[1], prev[2], prev[3], ref), _apply(x, y, yaw, ref)
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        r = abs(_wrap(yaw - prev[3]))
        if d < self.trans_m and r < self.rot:
            return None
        self.count += 1
        self.last_event_t = t
        return {'t': t, 'trans_m': d, 'rot_deg': math.degrees(r), 'count': self.count}

    def recent(self, t, window_s=5.0):
        """True if a jump happened within the last `window_s` seconds (use to distrust stored map-frame targets)."""
        return self.last_event_t is not None and (t - self.last_event_t) <= window_s
