#!/usr/bin/env python3
"""Watch map->odom and shout when it jumps (see map_jump_core.py).

Publishes /map_jump_count (std_msgs/Int32, latched, +1 per jump) and /map_jump_size (std_msgs/Float32, metres of the
last jump) and logs a WARN with the size. A follower or goal manager can subscribe and drop map-frame targets.
Only observes; it never changes TF or the map.
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from map_jump_core import JumpDetector  # noqa: E402


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Float32, Int32
    from tf2_ros import Buffer, TransformListener

    class Guard(Node):
        def __init__(self):
            super().__init__('map_jump_guard')
            p = self.declare_parameter
            p('trans_m', 0.3)
            p('rot_deg', 10.0)
            p('map_frame', 'map')
            p('odom_frame', 'odom')
            p('base_frame', 'base_link')
            p('rate_hz', 10.0)
            g = self.get_parameter
            self.det = JumpDetector(g('trans_m').value, g('rot_deg').value)
            self.tf = Buffer()
            TransformListener(self.tf, self)
            self.pub_n = self.create_publisher(Int32, 'map_jump_count', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.pub_d = self.create_publisher(Float32, 'map_jump_size', 5)
            self.pub_n.publish(Int32(data=0))
            self.last_lc = None   # (time, ref_id, loop_closure_id) of the newest accepted loop closure
            self.last_ref = None
            try:      # optional: only when rtabmap_msgs exists and rtabmap publishes info
                from rtabmap_msgs.msg import Info
                self.create_subscription(Info, 'info', self.info_cb, 10)
            except ImportError:
                pass
            self.create_timer(1.0 / g('rate_hz').value, self.tick)
            self.get_logger().info(f'map_jump_guard: {g("map_frame").value}->{g("odom_frame").value}, '
                                   f'jump = {g("trans_m").value} m or {g("rot_deg").value} deg')

        def info_cb(self, m):
            self.last_ref = m.ref_id
            if m.loop_closure_id > 0:
                self.last_lc = (self.get_clock().now().nanoseconds * 1e-9, m.ref_id, m.loop_closure_id)

        def tick(self):
            g = self.get_parameter
            try:
                t = self.tf.lookup_transform(g('map_frame').value, g('odom_frame').value, rclpy.time.Time())
            except Exception:  # noqa: BLE001 - not up yet
                return
            q, tr = t.transform.rotation, t.transform.translation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            try:      # where the robot is in odom: the jump is measured there, not at the odom origin
                ob = self.tf.lookup_transform(g('odom_frame').value, g('base_frame').value, rclpy.time.Time()).transform.translation
                ref = (ob.x, ob.y)
            except Exception:  # noqa: BLE001
                ref = (0.0, 0.0)
            ev = self.det.update(self.get_clock().now().nanoseconds * 1e-9, tr.x, tr.y, yaw, ref)
            if ev:
                self.pub_n.publish(Int32(data=ev['count']))
                self.pub_d.publish(Float32(data=float(ev['trans_m'])))
                now = self.get_clock().now().nanoseconds * 1e-9
                lc = (f'; last accepted loop closure {self.last_lc[1]}->{self.last_lc[2]} {now - self.last_lc[0]:.1f} s ago'
                      if self.last_lc else '; no loop closure accepted yet')
                self.get_logger().warn(f"MAP JUMP #{ev['count']}: {ev['trans_m']:.2f} m, {ev['rot_deg']:.0f} deg "
                                       f'-> now ({tr.x:.2f}, {tr.y:.2f}); map-frame targets are stale{lc}; '
                                       f'rtabmap node {self.last_ref}')

    rclpy.init()
    node = Guard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
