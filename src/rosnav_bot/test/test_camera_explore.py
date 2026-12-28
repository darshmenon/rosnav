import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import camera_explore as ce  # noqa: E402


def _cone_gain_factory(unknown, occupied, goal, fov=1.57, depth=20):
    """Same occlusion-aware cone cast the explorer uses, on a synthetic grid."""
    h, w = unknown.shape

    def gain(yaw):
        seen = set()
        n = 31
        for i in range(n):
            th = yaw - fov / 2 + fov * i / (n - 1)
            dy, dx = math.sin(th), math.cos(th)
            for r in range(1, depth + 1):
                cy, cx = int(round(goal[0] + dy * r)), int(round(goal[1] + dx * r))
                if not (0 <= cy < h and 0 <= cx < w) or occupied[cy, cx]:
                    break
                if unknown[cy, cx]:
                    seen.add((cy, cx))
        return len(seen)
    return gain


def test_best_yaw_faces_the_unknown_side():
    unknown = np.zeros((60, 60), bool)
    unknown[:, 40:] = True                      # unknown only to the +x side
    occ = np.zeros_like(unknown)
    g = _cone_gain_factory(unknown, occ, (30, 20))
    yaw, gain, _ = ce.best_goal_yaw(g, 16, approach_yaw=math.pi)   # arriving while facing -x (away)
    assert abs(yaw) < 0.5                       # chooses +x
    assert gain > g(math.pi)


def test_wall_between_goal_and_unknown_gives_zero_gain():
    unknown = np.zeros((60, 60), bool)
    unknown[:, 40:] = True
    occ = np.zeros_like(unknown)
    occ[:, 30] = True                           # wall at x=30
    g = _cone_gain_factory(unknown, occ, (30, 20))
    assert g(0.0) == 0


def test_tie_keeps_the_approach_heading():
    yaw, gain, g_app = ce.best_goal_yaw(lambda y: 5.0, 16, approach_yaw=0.7)
    assert yaw == 0.7 and gain == g_app == 5.0


def test_sweep_only_when_view_is_poor():
    assert ce.needs_sweep(3.0, 10.0) and not ce.needs_sweep(50.0, 10.0)


def test_quaternion_is_unit_and_encodes_yaw():
    x, y, z, w = ce.yaw_to_quaternion(1.2)
    assert abs(x * x + y * y + z * z + w * w - 1) < 1e-9
    assert abs(2 * math.atan2(z, w) - 1.2) < 1e-9


def test_track_map_blind_wall_is_remembered_per_heading():
    m = ce.TrackQualityMap(cell=0.5, alpha=0.5)
    for _ in range(6):
        m.update(2.0, 0.0, 0.0, ce.STATE_QUALITY['LOST'])      # facing +x at (2,0): blank wall
        m.update(2.0, 0.0, math.pi, ce.STATE_QUALITY['OK'])    # facing -x at the same place: fine
    assert m.blindness(2.0, 0.0, 0.0) > 0.9
    assert m.blindness(2.0, 0.0, math.pi) < 0.1
    assert m.blindness(10.0, 10.0, 0.0) == 0.0                  # never visited = neutral


def test_path_through_blind_zone_loses_to_equal_clear_path():
    m = ce.TrackQualityMap(cell=0.5, alpha=1.0)
    for x in np.arange(2.0, 4.0, 0.25):
        m.update(x, 0.0, 0.0, 0.0)                              # blind while heading +x along y=0
    blind_path = m.path_blindness((0.0, 0.0), (5.0, 0.0))
    clear_path = m.path_blindness((0.0, 3.0), (5.0, 3.0))
    assert blind_path > 0.3 and clear_path == 0.0
    # equal utility, penalty decides
    assert 10.0 - ce.blind_penalty(8.0, blind_path) < 10.0 - ce.blind_penalty(8.0, clear_path)


def test_ema_decays_toward_neutral():
    m = ce.TrackQualityMap(alpha=1.0)
    m.update(0, 0, 0, 0.0)
    for _ in range(300):
        m.decay_toward_neutral(0.05)
    assert m.blindness(0, 0, 0) == 0.0
