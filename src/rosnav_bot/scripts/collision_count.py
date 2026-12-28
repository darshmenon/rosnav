"""Count collision events from Gazebo contact messages (ros_gz_interfaces/Contacts).

Pure Python, no rclpy: the messages are only read through `.contacts`, `.collision1.name`
and `.collision2.name`, so tests can pass plain stand-ins.

A contact message lists every touching pair, and the robot stays in contact over many
messages. So an *event* is counted when a real contact appears after at least `gap_s`
seconds without one. A pair counts as real unless either collision name contains one of the
`ignore` fragments (default: the ground), and, when `robot` is given, only if one name
contains it. Wheels on the floor therefore never count; a wall or obstacle touching the
robot does.
"""

DEFAULT_IGNORE = ('ground_plane', 'ground', 'floor')


def real_contact(msg, robot='', ignore=DEFAULT_IGNORE):
    """True if the message holds a contact pair that is not just the robot on the ground."""
    for c in getattr(msg, 'contacts', []):
        a, b = c.collision1.name, c.collision2.name
        if any(f in a or f in b for f in ignore):
            continue
        if robot and robot not in a and robot not in b:
            continue
        return True
    return False


class CollisionCounter:
    def __init__(self, robot='', ignore=DEFAULT_IGNORE, gap_s=1.0):
        self.robot, self.ignore, self.gap_s = robot, tuple(ignore), float(gap_s)
        self.events = 0
        self._last_hit = None

    def feed(self, now_s, msg):
        """Process one message at time `now_s` (seconds). Returns True if it started an event."""
        if not real_contact(msg, self.robot, self.ignore):
            return False
        new = self._last_hit is None or now_s - self._last_hit >= self.gap_s
        self._last_hit = now_s
        if new:
            self.events += 1
        return new
