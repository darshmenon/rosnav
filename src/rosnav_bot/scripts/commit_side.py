"""Commit-to-a-side logic for head-on movers. Pure Python (no ROS), shared by dynamic_obstacle_predictor.py.

For each tracked mover that is walking at the robot, pick a side once it is close, hold it with hysteresis until the
mover is behind the robot, and report which side the robot should NOT take, so the keepout mask can close that side and
leave the other one open. See docs/COMMIT_SIDE_PROPOSAL.md. A hypothesis from an offline stand-in, not run in Gazebo.

Frames: all inputs are in one world frame (map). Robot pose is (x, y, yaw); a track is a dict with x, y, vx, vy and
optionally id. Side +1 means the robot's left (its +y), -1 its right.
"""
import math

HORIZON = 3.0           # s of constant-velocity prediction
KEEPOUT = 0.8           # m: a predicted pass closer than this to the robot's line is a threat
D_COMMIT = 4.0          # m: closing distance at which a side is picked
SIDE_OFFSET = 1.0       # m: lateral offset the robot is expected to take
HEADON_COS = 0.8        # mover heading within acos(0.8) of straight at the robot counts as head-on type
FLIP_GAP, FLIP_HOLD_S, FLIP_MARGIN = 0.15, 0.5, 0.3
VEL_EMA = 0.1           # weight of a new velocity sample (per update)
HEADON_HOLD_S = 1.0     # head-on type must hold this long before a side is picked
CLOSED_OFFSETS = (0.8, 1.6)   # m: shadow copies placed this far toward the side the robot should not take


def to_robot_frame(robot, x, y):
    c, s = math.cos(robot[2]), math.sin(robot[2])
    dx, dy = x - robot[0], y - robot[1]
    return c * dx + s * dy, -s * dx + c * dy


def predicted_pass(rel_pos, rel_vel, horizon=HORIZON):
    """(time of closest approach, lateral miss, distance then); positions/velocities relative to the robot, robot frame."""
    px, py = rel_pos
    ux, uy = rel_vel
    uu = ux * ux + uy * uy
    t = 0.0 if uu < 1e-9 else min(max(-(px * ux + py * uy) / uu, 0.0), horizon)
    cx, cy = px + ux * t, py + uy * t
    return t, cy, math.hypot(cx, cy)


def headon_type(v_robot_frame):
    s = math.hypot(*v_robot_frame)
    return s > 1e-6 and (-v_robot_frame[0] / s) >= HEADON_COS


class _TrackState:
    def __init__(self):
        self.v_est = None
        self.headon_s = 0.0
        self.side = 0.0
        self.bad_s = 0.0
        self.passed = False
        self.seen = 0.0
        self.commit_t = None            # time the side was first picked
        self.commit_dist = None         # centre distance to the mover at that moment


class CommitSide:
    def __init__(self, speed=0.3, d_commit=D_COMMIT, side_offset=SIDE_OFFSET):
        self.speed, self.d_commit, self.side_offset = speed, d_commit, side_offset
        self.tracks = {}
        self._last_t = None

    def sides(self):
        """{track id: side} for tracks that are committed and not yet passed."""
        return {k: st.side for k, st in self.tracks.items() if st.side != 0.0 and not st.passed}

    def commit_info(self):
        """{track id: {'side', 't', 'dist_m'}} for committed, not yet passed tracks (what to log for a sim run)."""
        return {k: {'side': st.side, 't': round(st.commit_t, 2), 'dist_m': round(st.commit_dist, 2)}
                for k, st in self.tracks.items() if st.side != 0.0 and not st.passed and st.commit_t is not None}

    def _gap_on_side(self, mover_rel, v_rel, side):
        r_y = side * self.side_offset
        _, cy, d = predicted_pass((mover_rel[0], mover_rel[1] - r_y), (v_rel[0] - self.speed, v_rel[1]))
        return abs(cy) if d < 2.0 else d

    def update(self, now_s, robot, tracks, speed=None):
        """Advance all tracks to time `now_s` (seconds) and return {track id: committed side}."""
        speed = self.speed if speed is None else speed
        dt = 0.0 if self._last_t is None else max(0.0, now_s - self._last_t)
        self._last_t = now_s
        alive = set()
        c, s = math.cos(robot[2]), math.sin(robot[2])
        for i, t in enumerate(tracks):
            key = t.get('id', i)
            alive.add(key)
            st = self.tracks.setdefault(key, _TrackState())
            st.seen = now_s
            v = (c * t['vx'] + s * t['vy'], -s * t['vx'] + c * t['vy'])
            st.v_est = v if st.v_est is None else (st.v_est[0] + VEL_EMA * (v[0] - st.v_est[0]),
                                                  st.v_est[1] + VEL_EMA * (v[1] - st.v_est[1]))
            mover = to_robot_frame(robot, t['x'], t['y'])
            if mover[0] < -0.5:
                st.passed = True
            t_ca, cy, _ = predicted_pass(mover, (st.v_est[0] - speed, st.v_est[1]))
            threat = abs(cy) < KEEPOUT and t_ca < HORIZON and mover[0] > -0.5
            st.headon_s = st.headon_s + dt if headon_type(st.v_est) else 0.0
            if (st.side == 0.0 and not st.passed and threat and math.hypot(*mover) < self.d_commit
                    and st.headon_s >= HEADON_HOLD_S):
                st.side = -1.0 if cy > 0 else 1.0
                if abs(cy) < 0.05:
                    st.side = 1.0
                st.commit_t, st.commit_dist = now_s, math.hypot(*mover)
            if st.side != 0.0 and not st.passed:
                held = self._gap_on_side(mover, st.v_est, st.side)
                other = self._gap_on_side(mover, st.v_est, -st.side)
                st.bad_s = st.bad_s + dt if held < FLIP_GAP else 0.0
                if st.bad_s >= FLIP_HOLD_S and other > held + FLIP_MARGIN:
                    st.side, st.bad_s = -st.side, 0.0
        for key in [k for k in self.tracks if k not in alive]:
            del self.tracks[key]                      # a track that vanished frees its commitment
        return self.sides()


def closed_side_centers(robot, shadow_centers, side, offsets=CLOSED_OFFSETS):
    """Copies of a track's shadow points shifted toward the side the robot should NOT take (opposite to `side`).

    `shadow_centers` are world points; the shift is along the robot's lateral axis."""
    nx, ny = -math.sin(robot[2]), math.cos(robot[2])
    out = []
    for (x, y) in shadow_centers:
        for d in offsets:
            out.append((x - side * d * nx, y - side * d * ny))
    return out
