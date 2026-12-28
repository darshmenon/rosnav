#!/usr/bin/env python3
"""
feature_lost_detector.py - fast visual tracking-lost flag from feature track quality.

tracking_lost_monitor.py infers loss from map->odom TF staleness, so it only
reacts after the SLAM backend stops publishing. This node reacts to the
feature tracker itself: it subscribes to `track_quality` (Float32 from
feature_track_viz.py: 1.0 OK, 0.5 WEAK, 0.0 LOST) and publishes
  /vslam/tracking_lost_fast  std_msgs/Bool    (True = lost)  -- NOT the TF-based topic
  /vslam/tracking_state      std_msgs/String  (latched: unknown|ok|weak|lost)

LostDetector is a pure state machine (no ROS) with hysteresis:
  lost    : quality <= lost_level for lost_frames consecutive samples
  recover : ok_frames consecutive samples > recover_level
  unknown : no sample for stale_after_s (or nothing yet)
All thresholds below are UNTUNED defaults.
"""
import math

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from std_msgs.msg import Bool, Float32, String
except ImportError:  # pure core stays importable (tests, no ROS sourced)
    rclpy = None
    Node = object

UNKNOWN, OK, WEAK, LOST = 'unknown', 'ok', 'weak', 'lost'


class LostDetector:
    """update(t, quality) -> state; check_stale(t) -> state (call on a timer)."""

    def __init__(self, lost_level=0.0,          # UNTUNED: quality <= this counts as a lost sample
                 lost_frames=5,                 # UNTUNED: consecutive lost samples to declare lost
                 recover_level=0.5,             # UNTUNED: quality must be > this to count as recovering
                 ok_frames=5,                   # UNTUNED: consecutive recovering samples to leave lost
                 weak_level=0.75,               # UNTUNED: quality < this (and not lost) is weak
                 stale_after_s=2.0):            # UNTUNED: no sample this long -> unknown
        self.lost_level, self.lost_frames = float(lost_level), int(lost_frames)
        self.recover_level, self.ok_frames = float(recover_level), int(ok_frames)
        self.weak_level, self.stale_after_s = float(weak_level), float(stale_after_s)
        self.state, self.last_t = UNKNOWN, None
        self._bad, self._good = 0, 0
        self.rejected = 0

    def _stale(self, t):
        return self.last_t is None or (t - self.last_t) > self.stale_after_s

    def check_stale(self, t):
        if self.state != UNKNOWN and self._stale(t):
            self.state, self._bad, self._good = UNKNOWN, 0, 0
        return self.state

    def update(self, t, quality):
        try:
            q = float(quality)
            t = float(t)
        except (TypeError, ValueError):
            self.rejected += 1
            return self.state
        if not (math.isfinite(q) and math.isfinite(t)):
            self.rejected += 1                   # NaN/inf: ignore, keep state
            return self.state
        if self.last_t is not None and t < self.last_t:
            self.rejected += 1                   # time went backwards
            return self.state
        if self.last_t is not None and self._stale(t):
            self.state, self._bad, self._good = UNKNOWN, 0, 0
        self.last_t = t
        q = min(1.0, max(0.0, q))

        self._bad = self._bad + 1 if q <= self.lost_level else 0
        self._good = self._good + 1 if q > self.recover_level else 0

        if self.state == LOST:
            if self._good >= self.ok_frames:
                self.state = OK if q >= self.weak_level else WEAK
        elif self._bad >= self.lost_frames:
            self.state = LOST
        elif q <= self.lost_level:
            pass                                 # isolated dropout: hold state
        else:
            self.state = OK if q >= self.weak_level else WEAK
        return self.state


class FeatureLostNode(Node):
    def __init__(self):
        super().__init__('feature_lost_detector')
        d = LostDetector()
        p = self.declare_parameter
        p('quality_topic', 'track_quality')
        p('lost_topic', '/vslam/tracking_lost_fast')
        p('state_topic', '/vslam/tracking_state')
        p('lost_level', d.lost_level)
        p('lost_frames', d.lost_frames)
        p('recover_level', d.recover_level)
        p('ok_frames', d.ok_frames)
        p('weak_level', d.weak_level)
        p('stale_after_s', d.stale_after_s)
        g = lambda k: self.get_parameter(k).value
        self.det = LostDetector(g('lost_level'), g('lost_frames'), g('recover_level'),
                                g('ok_frames'), g('weak_level'), g('stale_after_s'))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_lost = self.create_publisher(Bool, g('lost_topic'), latched)
        self.pub_state = self.create_publisher(String, g('state_topic'), latched)
        self.create_subscription(Float32, g('quality_topic'), self._on_q, 10)
        self.create_timer(0.5, self._tick)
        self._last_pub = None
        self.get_logger().info(
            f"feature_lost_detector: {g('quality_topic')} -> {g('lost_topic')} / {g('state_topic')} "
            f"(UNTUNED lost_level={self.det.lost_level} lost_frames={self.det.lost_frames} "
            f"recover_level={self.det.recover_level} ok_frames={self.det.ok_frames} "
            f"weak_level={self.det.weak_level} stale_after_s={self.det.stale_after_s})")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_q(self, msg):
        before = self.det.state
        st = self.det.update(self._now(), msg.data)
        self.get_logger().debug(f'quality={msg.data:.2f} state={st}')
        self._publish(before, st)

    def _tick(self):
        before = self.det.state
        self._publish(before, self.det.check_stale(self._now()))

    def _publish(self, before, st):
        if st == self._last_pub:
            return
        self._last_pub = st
        self.pub_state.publish(String(data=st))
        self.pub_lost.publish(Bool(data=(st == LOST)))
        self.get_logger().info(f'tracking state {before} -> {st} '
                               f'(rejected samples so far: {self.det.rejected})')


def main(args=None):
    if rclpy is None:
        raise SystemExit('rclpy not available: source ROS 2 first')
    rclpy.init(args=args)
    node = FeatureLostNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
