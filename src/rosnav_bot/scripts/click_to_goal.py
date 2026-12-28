#!/usr/bin/env python3
"""Click a point in the camera image -> Nav2 goal there.

rqt_image_view can publish a left mouse click (tick "publish mouse click" -> `<image_topic>_mouse_left`,
geometry_msgs/Point, x/y = pixel). This node reads the depth under that pixel, turns it into a 3D point with the
camera intrinsics, moves it into the map frame with TF, stops `standoff` metres short of it (so a click on a wall
does not send the robot into the wall), faces it, and publishes a PoseStamped on /goal_pose (Nav2 picks it up).
The geometry is pure numpy (`click_to_map_goal`) and unit-tested.
"""
import math

import numpy as np


def patch_depth(depth, u, v, half=2):
    """Median of the valid depths in a (2*half+1)^2 patch around pixel (u, v); None if there is none."""
    h, w = depth.shape[:2]
    u, v = int(round(u)), int(round(v))
    if not (0 <= u < w and 0 <= v < h):
        return None
    p = depth[max(v - half, 0):v + half + 1, max(u - half, 0):u + half + 1].astype(np.float64)
    p = p[np.isfinite(p) & (p > 0.0)]
    return float(np.median(p)) if p.size else None


def quat_to_rot(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def click_to_map_goal(u, v, z, fx, fy, cx, cy, cam_rot, cam_t, robot_xy, standoff=0.5, max_range=6.0):
    """Pixel + depth -> (goal_x, goal_y, goal_yaw) in the map frame, or None if out of range.

    cam_rot/cam_t: optical frame -> map (3x3, 3). The goal is pulled `standoff` back toward the robot and
    faces the clicked point.
    """
    if z is None or not (0.0 < z <= max_range):
        return None
    p_opt = np.array([(u - cx) * z / fx, (v - cy) * z / fy, z])
    p = np.asarray(cam_rot) @ p_opt + np.asarray(cam_t)
    dx, dy = p[0] - robot_xy[0], p[1] - robot_xy[1]
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return None
    back = min(standoff, max(d - 0.1, 0.0))
    return (float(p[0] - dx / d * back), float(p[1] - dy / d * back), math.atan2(dy, dx))


def main():
    import rclpy
    from geometry_msgs.msg import Point, PoseStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import Buffer, TransformListener
    from depth_to_scan import decode_depth
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from trackability_core import snap_to_free

    class ClickGoal(Node):
        def __init__(self):
            super().__init__('click_to_goal')
            p = self.declare_parameter
            p('click_topic', 'camera/image_raw_mouse_left')
            p('depth_topic', 'camera/depth/image_raw')
            p('info_topic', 'camera/camera_info')
            p('map_frame', 'map')
            p('base_frame', 'base_link')
            p('standoff', 0.5)
            p('max_range', 6.0)
            self.depth = self.info = None
            self.tf = Buffer()
            TransformListener(self.tf, self)
            g = self.get_parameter
            self.create_subscription(Image, g('depth_topic').value, lambda m: setattr(self, 'depth', m), qos_profile_sensor_data)
            self.create_subscription(CameraInfo, g('info_topic').value, lambda m: setattr(self, 'info', m), 1)
            self.create_subscription(Point, g('click_topic').value, self.on_click, 10)
            self.pub = self.create_publisher(PoseStamped, 'goal_pose', 10)
            self.costmap = None
            self.create_subscription(OccupancyGrid, 'global_costmap/costmap', lambda m: setattr(self, 'costmap', m),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.get_logger().info(f'click_to_goal: clicks on {g("click_topic").value} -> /goal_pose')

        def on_click(self, pt):
            if self.depth is None or self.info is None:
                self.get_logger().warn('click ignored: no depth image / camera_info yet')
                return
            m, g = self.depth, self.get_parameter
            d = decode_depth(bytes(m.data), m.width, m.height, m.step, m.encoding)
            if d is None:
                self.get_logger().warn(f'click ignored: unsupported depth encoding {m.encoding}')
                return
            z = patch_depth(d, pt.x, pt.y)
            try:
                tc = self.tf.lookup_transform(g('map_frame').value, m.header.frame_id, rclpy.time.Time())
                tb = self.tf.lookup_transform(g('map_frame').value, g('base_frame').value, rclpy.time.Time())
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'click ignored: TF not available: {e}')
                return
            r, t = tc.transform.rotation, tc.transform.translation
            k = self.info.k
            goal = click_to_map_goal(pt.x, pt.y, z, k[0], k[4], k[2], k[5],
                                     quat_to_rot(r.x, r.y, r.z, r.w), (t.x, t.y, t.z),
                                     (tb.transform.translation.x, tb.transform.translation.y),
                                     g('standoff').value, g('max_range').value)
            if goal is None:
                self.get_logger().warn(f'click at ({pt.x:.0f}, {pt.y:.0f}) ignored: depth {z} m is missing or beyond '
                                       f'{g("max_range").value} m')
                return
            if self.costmap is not None:        # a click on a wall / inflated cell -> nearest free cell
                c = self.costmap
                snapped = snap_to_free(np.array(c.data, dtype=np.int16).reshape(c.info.height, c.info.width), c.info.resolution,
                                       c.info.origin.position.x, c.info.origin.position.y, goal[0], goal[1])
                if snapped is None:
                    self.get_logger().warn('click ignored: no free cell within 1.5 m of it')
                    return
                goal = (snapped[0], snapped[1], goal[2])
            out = PoseStamped()
            out.header.frame_id = g('map_frame').value
            out.header.stamp = self.get_clock().now().to_msg()
            out.pose.position.x, out.pose.position.y = goal[0], goal[1]
            out.pose.orientation.z, out.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
            self.pub.publish(out)
            self.get_logger().info(f'click ({pt.x:.0f}, {pt.y:.0f}) depth {z:.2f} m -> goal ({goal[0]:.2f}, {goal[1]:.2f})')

    rclpy.init()
    node = ClickGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    import os
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    main()
