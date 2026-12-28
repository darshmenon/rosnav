#!/usr/bin/env python3
"""Hand-off pose helper: where a mobile base should stop so an arm can pick a target, and how to check it got there.

Pure Python, no ROS. Frame: whatever frame the inputs share (usually `map`); yaw is radians, 0 = +x.

  handoff_goal(target, approach_from, standoff=0.48, ...)   -> goal pose standing `standoff` m from the target, facing it,
                                                               kept clear of known keep-out rectangles (platform edges)
  final_correction(actual, goal)                            -> the small move left to do after Nav2 stops (it only holds
                                                               xy_goal_tolerance 0.25 m, yaw 0.25 rad)
  verify_handoff(actual, target, ...)                       -> is the base within the pick window of the target

Standoff, reach, footprint and tolerances are required arguments (PICKPLACE_EXAMPLE shows one arm's values).
Written for the pickplace-rl-mobile hand-off (docs/base_stays_put.md there: arm reach 0.52 to 0.56 m with the tool vertical,
stop pose at most about 0.48 m from the cube, platform edge blocks the base). Numbers are theirs, measured in MuJoCo,
a guess for any real robot. Not run with Nav2 or Gazebo. See docs/HANDOFF_HELPER.md.
"""
import math

# No hidden defaults: the arm decides the standoff and reach, the chassis decides the footprint, so the caller passes them.
# Example values (pickplace-rl-mobile, MuJoCo, tool vertical; a guess for any real robot or for other arms):
PICKPLACE_EXAMPLE = dict(standoff=0.48, max_reach=0.52, tolerance=0.03, yaw_tol=0.10,
                         footprint=(-0.225, 0.225, 0.175))      # footprint = (x_back (negative), x_front, half_width)
# Another arm will differ: the UR3 review (board #20) reports 0.44 m reachable and 0.48 m not for a tall target with a
# 0.15 m tool at z 0.20, so reuse of the pickplace numbers on a UR3 is a mistake. Take the numbers from your own reach map.
EDGE_MARGIN_M = 0.02


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def footprint_corners(pose, footprint, margin=0.0):
    back, front, half = footprint
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(back - margin, -half - margin), (front + margin, -half - margin),
           (front + margin, half + margin), (back - margin, half + margin)]
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


def overlaps_rect(pose, rect, footprint, margin=EDGE_MARGIN_M):
    """True if the (margin-grown) footprint overlaps the axis-aligned rect (xmin, xmax, ymin, ymax). Separating axes."""
    xmin, xmax, ymin, ymax = rect
    poly = footprint_corners(pose, footprint, margin)
    if max(p[0] for p in poly) <= xmin or min(p[0] for p in poly) >= xmax:
        return False
    if max(p[1] for p in poly) <= ymin or min(p[1] for p in poly) >= ymax:
        return False
    rect_pts = [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]
    for i in range(4):
        ax, ay = poly[(i + 1) % 4][0] - poly[i][0], poly[(i + 1) % 4][1] - poly[i][1]
        nx, ny = -ay, ax
        p = [nx * q[0] + ny * q[1] for q in poly]
        r = [nx * q[0] + ny * q[1] for q in rect_pts]
        if max(p) <= min(r) or max(r) <= min(p):
            return False
    return True


def blocked(pose, keepout, footprint, margin=EDGE_MARGIN_M):
    return any(overlaps_rect(pose, r, footprint, margin) for r in keepout)


def reach_at(max_reach, reach_table=None, target_z=None):
    """Reach radius for a target height: linear interpolation in `reach_table` [(z, radius), ...] (sorted or not, clamped to
    the end values) when both the table and `target_z` are given, else the scalar `max_reach` fallback.
    Pickplace's tool-vertical IK radius (their note, MuJoCo): 0.56 at pinch z 0.1325, 0.55 at 0.20, 0.52 at 0.30, 0.47 at
    0.38, 0.40 at 0.45; the UR3 reachlens (0.44 ok, 0.48 not at 0.20 above its base) agrees at the heights compared."""
    if not reach_table or target_z is None:
        return max_reach
    t = sorted((float(z), float(r)) for z, r in reach_table)
    if target_z <= t[0][0]:
        return t[0][1]
    if target_z >= t[-1][0]:
        return t[-1][1]
    for (z0, r0), (z1, r1) in zip(t, t[1:]):
        if z0 <= target_z <= z1:
            return r0 + (r1 - r0) * (target_z - z0) / (z1 - z0)
    return max_reach


def clearance(pose, keepout, footprint, samples=12):
    """Smallest distance from the footprint outline to any keep-out rectangle (0 if they touch); inf if no keep-out."""
    if not keepout:
        return math.inf
    c = footprint_corners(pose, footprint)
    pts = []
    for i in range(4):
        a, b = c[i], c[(i + 1) % 4]
        pts += [(a[0] + (b[0] - a[0]) * k / samples, a[1] + (b[1] - a[1]) * k / samples) for k in range(samples)]
    best = math.inf
    for (xmin, xmax, ymin, ymax) in keepout:
        for (x, y) in pts:
            best = min(best, math.hypot(max(xmin - x, 0.0, x - xmax), max(ymin - y, 0.0, y - ymax)))
    return best


def handoff_goal(target, approach_from, *, standoff, max_reach, footprint, keepout=(), edge_margin=EDGE_MARGIN_M,
                 max_swing_deg=90.0, step_deg=5.0, prefer_y_sign=0, side_bias_deg=0.0, tie_break_y=-1,
                 reach_table=None, target_z=None):
    """Goal pose `standoff` m from `target`, base centre facing it.

    approach_from: (x, y) the base comes from (its current position); the preferred stop is on the line from the target
    toward it. keepout: rectangles (xmin, xmax, ymin, ymax), e.g. a platform. If the preferred pose overlaps one, the stop
    point is swung round the target in `step_deg` steps up to `max_swing_deg` on either side.
    `standoff`, `max_reach` and `footprint` are required keyword arguments (see PICKPLACE_EXAMPLE): nothing is assumed about
    the arm or the chassis. `reach_table` [(target z, reach radius), ...] with `target_z` makes the reach depend on the target
    height (`reach_at`); `max_reach` stays the scalar fallback.
    Among the clear poses the one with the **smallest swing from the base's current direction** wins (pickplace's result:
    small-swing poses reach the lift, 70 to 90 degree swings often do not). Equal swings (the mirror poses) are decided,
    in order, by (1) the larger clearance from the keep-out rectangles, then (2) `tie_break_y`: -1 takes the pose with the
    lower y, +1 the higher y. Step (2) is arbitrary by nature (a symmetric scene has no better side); it is explicit so the
    choice is visible and can be set, not hidden in the loop order.
    Side bias (default off): with prefer_y_sign = +1 or -1, a pose whose y is on the other side of the target's y costs
    `side_bias_deg` extra degrees, so a clear pose on the preferred side is chosen unless it needs that many more degrees.
    Returns {'status': 'ok'|'blocked'|'out_of_reach'|'degenerate', 'pose': (x, y, yaw) or None, 'standoff', 'swing_deg',
    'reason'}. 'out_of_reach' if the standoff itself exceeds max_reach (the arm cannot pick from there).
    """
    max_reach = reach_at(max_reach, reach_table, target_z)
    if standoff > max_reach:
        return {'status': 'out_of_reach', 'pose': None, 'standoff': standoff, 'swing_deg': 0.0, 'reach_m': max_reach,
                'reason': f'standoff {standoff:.2f} m is more than the reach {max_reach:.2f} m at this target height'}
    dx, dy = approach_from[0] - target[0], approach_from[1] - target[1]
    if math.hypot(dx, dy) < 1e-6:
        return {'status': 'degenerate', 'pose': None, 'standoff': standoff, 'swing_deg': 0.0,
                'reason': 'approach_from equals the target: no direction to approach along'}
    base_angle = math.atan2(dy, dx)
    offsets = [0.0]
    k = 1
    while k * step_deg <= max_swing_deg:
        offsets += [math.radians(k * step_deg), -math.radians(k * step_deg)]
        k += 1
    cands = []
    for off in offsets:
        a = base_angle + off
        x, y = target[0] + standoff * math.cos(a), target[1] + standoff * math.sin(a)
        pose = (x, y, math.atan2(target[1] - y, target[0] - x))
        if blocked(pose, keepout, footprint, edge_margin):
            continue
        cost = abs(math.degrees(off))
        if prefer_y_sign and (y - target[1]) * prefer_y_sign < 0:
            cost += side_bias_deg
        cands.append((round(cost, 6), -round(min(clearance(pose, keepout, footprint), 1e6), 6),
                      -y * tie_break_y, off, pose))
    best = min(cands, key=lambda c: c[:3]) if cands else None
    if best is not None:
        best = (best[0], best[3], best[4])
    if best is not None:
        return {'status': 'ok', 'pose': best[2], 'standoff': standoff, 'swing_deg': round(math.degrees(best[1]), 1),
                'reason': ''}
    return {'status': 'blocked', 'pose': None, 'standoff': standoff, 'swing_deg': 0.0,
            'reason': f'every stop point within {max_swing_deg:.0f} deg of the approach line overlaps a keep-out area'}


def final_correction(actual, goal):
    """Move still needed, in the base frame: forward, left, and yaw (rad) to turn. Positive forward = ahead of the base."""
    dx, dy = goal[0] - actual[0], goal[1] - actual[1]
    c, s = math.cos(actual[2]), math.sin(actual[2])
    return {'forward_m': c * dx + s * dy, 'left_m': -s * dx + c * dy, 'yaw_rad': _wrap(goal[2] - actual[2]),
            'distance_m': math.hypot(dx, dy)}


def verify_handoff(actual, target, *, standoff, tolerance, max_reach, yaw_tol, reach_table=None, target_z=None):
    """Is the base in the pick window? Checks centre-to-target distance and that the base faces the target."""
    max_reach = reach_at(max_reach, reach_table, target_z)
    d = math.hypot(target[0] - actual[0], target[1] - actual[1])
    facing = _wrap(math.atan2(target[1] - actual[1], target[0] - actual[0]) - actual[2])
    reasons = []
    if d > max_reach:
        reasons.append(f'target {d:.3f} m away, more than max_reach {max_reach:.2f} m')
    elif abs(d - standoff) > tolerance:
        reasons.append(f'target {d:.3f} m away, wanted {standoff:.2f} +/- {tolerance:.2f} m')
    if abs(facing) > yaw_tol:
        reasons.append(f'base is {facing:.2f} rad off facing the target (limit {yaw_tol:.2f})')
    return {'ok': not reasons, 'distance_m': d, 'facing_error_rad': facing, 'reasons': reasons}
