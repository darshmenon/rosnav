#!/usr/bin/env python3
"""
tracking_lost_monitor.py - tells the rest of the stack when visual tracking is lost.

A camera SLAM backend that loses tracking stops updating the map->odom
transform. This node watches that transform's stamp and publishes a
std_msgs/Bool on `lost_topic` (True = lost): True once when the transform has
not been updated for `lost_after` seconds, and False once it updates again.
While lost it repeats True every `repeat_period` seconds, so a late subscriber
still hears it. visual_health_map.py listens to this topic; so can any other node.

Backend-agnostic: it only needs map->odom on /tf.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage


class LostDetector:
    """Pure state machine. update(now, last_stamp) -> list of Bool messages to publish (usually empty)."""

    def __init__(self, lost_after=2.0, repeat_period=5.0):
        self.lost_after, self.repeat_period = float(lost_after), float(repeat_period)
        self.lost, self._last_sent = False, None
        self.events = 0

    def update(self, now, last_stamp):
        if last_stamp is None:                      # never seen the transform: not "lost", just not started
            return []
        age = now - last_stamp
        if not self.lost and age > self.lost_after:
            self.lost, self._last_sent = True, now
            self.events += 1
            return [True]
        if self.lost and age <= self.lost_after:
            self.lost, self._last_sent = False, None
            return [False]
        if self.lost and now - self._last_sent >= self.repeat_period:
            self._last_sent = now
            return [True]
        return []


class TrackingLostMonitor(Node):
    def __init__(self):
        super().__init__('tracking_lost_monitor')
        self.declare_parameter('lost_topic', '/vslam/tracking_lost')
        self.declare_parameter('lost_after', 2.0)
        self.declare_parameter('repeat_period', 5.0)
        self._det = LostDetector(self.get_parameter('lost_after').value, self.get_parameter('repeat_period').value)
        self._last = None
        self._pub = self.create_publisher(Bool, self.get_parameter('lost_topic').value, QoSProfile(depth=10))
        self.create_subscription(TFMessage, '/tf', self._on_tf, 100)
        self.create_timer(0.5, self._tick)

    def _on_tf(self, msg):
        if any(t.header.frame_id == 'map' and t.child_frame_id == 'odom' for t in msg.transforms):
            self._last = self.get_clock().now().nanoseconds * 1e-9

    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        for v in self._det.update(now, self._last):
            self._pub.publish(Bool(data=v))
            self.get_logger().warn('tracking LOST (map->odom stopped)' if v else 'tracking recovered',
                                   throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = TrackingLostMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
