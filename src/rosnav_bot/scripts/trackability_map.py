#!/usr/bin/env python3
"""ROS node for trackability_core: learn where the camera loses visual features, publish it.

Listens to /track_quality (std_msgs/Float32: OK=1, WEAK=0.5, LOST=0, published by feature_track_viz.py, so
there is one ORB pipeline), looks up the robot pose in the map frame, paints the camera wedge into a world grid and publishes
  /trackability              nav_msgs/OccupancyGrid  0 = well tracked ... 100 = lost, -1 = unseen (RViz)
  /trackability_speed_limit  nav2_msgs/SpeedLimit    percentage; slows before a patch where tracking was lost
The speed limit is only published; wire it to a Nav2 SpeedFilter topic to act on it (not done yet).
"""
import math
import os
import sys


sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from trackability_core import TrackabilityGrid  # noqa: E402


def main():
    import rclpy
    from nav2_msgs.msg import SpeedLimit
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from std_msgs.msg import Float32
    from tf2_ros import Buffer, TransformListener

    class TrackMap(Node):
        def __init__(self):
            super().__init__('trackability_map')
            p = self.declare_parameter
            p('quality_topic', 'track_quality')
            p('map_frame', 'map')
            p('base_frame', 'base_link')
            p('size_m', 80.0)
            p('resolution', 0.25)
            p('publish_every', 10)
            p('min_speed_pct', 35.0)
            g = self.get_parameter
            self.grid = TrackabilityGrid(g('size_m').value, g('resolution').value)
            self.n = 0
            self.occ = None
            self.tf = Buffer()
            TransformListener(self.tf, self)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, 'map', self._on_map, latched)   # walls block the camera wedge
            self.pub = self.create_publisher(OccupancyGrid, 'trackability', latched)
            self.pub_speed = self.create_publisher(SpeedLimit, 'trackability_speed_limit', 10)
            self.create_subscription(Float32, g('quality_topic').value, self.on_quality, 10)
            self.get_logger().info(f'trackability_map: {g("quality_topic").value} -> /trackability, '
                                   f'{g("size_m").value:.0f} m grid @ {g("resolution").value} m')

        def _on_map(self, m):
            import numpy as np
            self.occ = (np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width), m.info.resolution,
                        m.info.origin.position.x, m.info.origin.position.y)

        def on_quality(self, msg):
            g = self.get_parameter
            try:
                t = self.tf.lookup_transform(g('map_frame').value, g('base_frame').value, rclpy.time.Time())
            except Exception as e:  # noqa: BLE001 - TF not up yet
                self.get_logger().warn(f'no {g("map_frame").value}->{g("base_frame").value} yet: {e}',
                                       throttle_duration_sec=10.0)
                return
            q, tr = t.transform.rotation, t.transform.translation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.grid.update(tr.x, tr.y, yaw, float(min(max(msg.data, 0.0), 1.0)),
                             occupancy=self.occ)
            self.n += 1
            sl = SpeedLimit()
            sl.header.stamp = self.get_clock().now().to_msg()
            sl.header.frame_id = g('map_frame').value
            sl.percentage = True
            sl.speed_limit = float(100.0 * self.grid.speed_scale(tr.x, tr.y, yaw, floor=g('min_speed_pct').value / 100.0))
            self.pub_speed.publish(sl)
            if self.n % int(g('publish_every').value) == 0:
                grid = OccupancyGrid()
                grid.header.stamp = self.get_clock().now().to_msg()
                grid.header.frame_id = g('map_frame').value
                grid.info.resolution = self.grid.res
                grid.info.width = grid.info.height = self.grid.n
                grid.info.origin.position.x = grid.info.origin.position.y = -self.grid.half
                grid.info.origin.orientation.w = 1.0
                grid.data = self.grid.to_occupancy().ravel().tolist()
                self.pub.publish(grid)
            if self.n % 100 == 0:
                self.get_logger().info(f'frame {self.n}: quality {msg.data:.1f}, speed limit {sl.speed_limit:.0f}%')

    rclpy.init()
    node = TrackMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
