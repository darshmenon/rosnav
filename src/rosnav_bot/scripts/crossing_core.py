"""Scripted one-mover encounters (crossing / head-on) for Nav2: trial geometry and scoring. Pure Python, no ROS.

Coordinates are the robot start frame (= the map frame of a map made at the spawn): the robot starts at (0, 0) facing +x
and drives to (goal_distance, 0). The mover ignores the robot and walks one straight line, timed so that a robot driving
at `robot_speed` would meet it halfway.
"""
import math
import random
from collections import deque

KINDS = ('crossing', 'head_on')
FOOTPRINT = (-0.10, 0.45, 0.25)      # x_back, x_front, half width of the diff-drive footprint, m
MOVER_RADIUS = 0.25                  # models/dynamic_obstacle
MOVING_SPEED, MOVING_YAW_RATE = 0.03, 0.10   # above either, the robot counts as moving
SPEED_WINDOW_S = 0.5
CONTACT_GAP_S = 1.0                  # touches closer together than this are one contact
PERSONAL_SPACE_M = 0.5              # footprint gap under this is inside personal space
INTERACTION_M = 1.0                  # a trial where the gap never fell below this did not test anything


def make_trial(kind, seed, goal_distance=5.0, robot_speed=0.3):
    """Where the mover starts, its heading and speed, and how far it walks. Same arguments, same trial."""
    if kind not in KINDS:
        raise ValueError(f'kind must be one of {KINDS}, got {kind!r}')
    rng = random.Random(f'{kind}:{seed}')
    speed = rng.uniform(0.3, 0.5)
    offset = rng.uniform(-1.5, 1.5)                  # s, early or late at the meeting point
    side = rng.choice((-1.0, 1.0))
    meet = goal_distance / 2.0
    robot_time = max(meet - FOOTPRINT[1], 0.0) / robot_speed + 1.0     # 1 s to get going
    lead = min(max(speed * (robot_time + offset), 1.0), 4.0)           # room walls limit the run-up
    if kind == 'crossing':
        start, heading = (meet, side * lead), -side * math.pi / 2
        travel = 2 * lead
    else:                                            # slightly off the line, so passing on one side is possible
        start, heading = (meet + lead, side * rng.uniform(0.0, 0.2)), math.pi
        travel = meet + lead + 0.5
    return {'kind': kind, 'seed': seed, 'start': start, 'heading': heading, 'speed': round(speed, 3),
            'travel': round(travel, 3), 'goal': (goal_distance, 0.0)}


def clearance(robot, mover, radius=MOVER_RADIUS):
    """Gap between the robot footprint at robot=(x, y, yaw) and a round mover; negative means overlap."""
    back, front, half = FOOTPRINT
    dx, dy = mover[0] - robot[0], mover[1] - robot[1]
    c, s = math.cos(robot[2]), math.sin(robot[2])
    bx, by = c * dx + s * dy, -s * dx + c * dy
    outside = math.hypot(max(back - bx, bx - front, 0.0), max(abs(by) - half, 0.0))
    if outside > 0:
        return outside - radius
    return -min(bx - back, front - bx, half - abs(by)) - radius


class Score:
    def __init__(self, goal, goal_tolerance=0.35):
        self.goal, self.tol = goal, goal_tolerance
        self.hist = deque()
        self.t0 = self.last_t = None
        self.min_clearance = None
        self.contacts = self.moving_contacts = 0
        self.last_touch = None
        self.frozen_s = 0.0
        self.personal_space_s = 0.0
        self.reached_s = None

    def _moving(self):
        (t0, a), (t1, b) = self.hist[0], self.hist[-1]
        if t1 - t0 <= 0:
            return False
        turn = abs(math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2])))
        return math.hypot(b[0] - a[0], b[1] - a[1]) / (t1 - t0) > MOVING_SPEED or turn / (t1 - t0) > MOVING_YAW_RATE

    def add(self, t, robot, mover, driving=None):
        """driving: whether the robot is being commanded to move. A pushed robot moves without driving, so the
        measured motion is only used when no command information is given."""
        self.t0 = t if self.t0 is None else self.t0
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        self.hist.append((t, robot))
        while len(self.hist) > 2 and t - self.hist[1][0] >= SPEED_WINDOW_S:
            self.hist.popleft()
        moving = self._moving()
        gap = clearance(robot, mover)
        self.min_clearance = gap if self.min_clearance is None else min(self.min_clearance, gap)
        if gap < PERSONAL_SPACE_M:
            self.personal_space_s += dt
        if gap < 0:
            if self.last_touch is None or t - self.last_touch > CONTACT_GAP_S:      # judged when the contact starts
                self.contacts += 1
                self.moving_contacts += bool(moving if driving is None else driving)
            self.last_touch = t
        if self.reached_s is None:
            if math.hypot(robot[0] - self.goal[0], robot[1] - self.goal[1]) <= self.tol:
                self.reached_s = t - self.t0
            elif not moving and len(self.hist) > 1 and t - self.t0 > SPEED_WINDOW_S:
                self.frozen_s += dt

    def result(self, timeout):
        reached = self.reached_s is not None and self.reached_s <= timeout
        return {'success': reached and self.moving_contacts == 0, 'reached': reached,
                'time_s': None if self.reached_s is None else round(self.reached_s, 1),
                'contacts': self.contacts, 'moving_contacts': self.moving_contacts,
                'min_clearance_m': None if self.min_clearance is None else round(self.min_clearance, 3),
                'interaction': self.min_clearance is not None and self.min_clearance < INTERACTION_M,
                'frozen_s': round(self.frozen_s, 1), 'personal_space_s': round(self.personal_space_s, 1)}


def summarize(rows):
    """Markdown table per (arm, kind). Invalid trials are counted apart and never enter the rates."""
    groups = {}
    for r in rows:
        groups.setdefault((r['arm'], r['kind']), []).append(r)
    out = ['| Arm | Kind | Valid | Invalid | Success | Moving contact | Any contact | No interaction | Median min clearance m | Mean frozen s |',
           '|---|---|---|---|---|---|---|---|---|---|']
    for (arm, kind), g in sorted(groups.items()):
        v = [r for r in g if r.get('valid')]
        n = len(v)
        if not n:
            out.append(f'| {arm} | {kind} | 0 | {len(g)} | - | - | - | - | - | - |')
            continue
        gaps = sorted(r['min_clearance_m'] for r in v)
        median = (gaps[(n - 1) // 2] + gaps[n // 2]) / 2
        out.append(f"| {arm} | {kind} | {n} | {len(g) - n} | {sum(r['success'] for r in v)}/{n} | "
                   f"{sum(r['moving_contacts'] > 0 for r in v)}/{n} | {sum(r['contacts'] > 0 for r in v)}/{n} | "
                   f"{sum(not r['interaction'] for r in v)}/{n} | {median:.2f} | {sum(r['frozen_s'] for r in v) / n:.1f} |")
    return '\n'.join(out)
