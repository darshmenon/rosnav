#!/usr/bin/env python3
"""Depth image -> LaserScan, so Nav2 can avoid obstacles with a camera and no lidar.

Unlike the stock depthimage_to_laserscan (one image row, so the floor or a table edge
fools it), every pixel is projected to 3D with the camera's pitch and mount height, floor
points are thrown away, and only points between `obstacle_min` and `obstacle_max` above
the floor count. The nearest one per bearing bin becomes the range. The same code
works on Humble and Jazzy.
"""
import math

import numpy as np


def depth_to_ranges(depth, fx, fy, cx, cy, *, cam_height=0.15, pitch=0.0873,
                    obstacle_min=0.08, obstacle_max=0.9, range_min=0.25, range_max=6.0,
                    angle_min=-0.8, angle_max=0.8, n_bins=160, stride=2, cam_x=0.0):
    """depth (H,W) metres -> (ranges[n_bins] with inf for free, counts[n_bins]).

    Bearing/range are measured from the robot's base frame (0 = straight ahead, + = left);
    cam_x is how far ahead of that origin the camera sits.
    """
    d = np.asarray(depth, dtype=np.float32)[::stride, ::stride]
    d = np.where(np.isfinite(d), d, 0.0)       # inf/NaN = no return; 0 is rejected below
    h, w = d.shape
    v, u = np.mgrid[0:h, 0:w]
    z = d
    x = (u * stride - cx) * z / fx            # optical x: right
    y = (v * stride - cy) * z / fy            # optical y: down
    sp, cp = math.sin(pitch), math.cos(pitch)
    fwd = z * cp + y * sp + cam_x              # base-frame forward
    up = cam_height - (z * sp + y * cp)        # height above the floor
    lat = -x                                   # base-frame left
    rng = np.hypot(fwd, lat)
    ang = np.arctan2(lat, fwd)
    ok = (np.isfinite(z) & (z > 0.0) & (up >= obstacle_min) & (up <= obstacle_max)
          & (rng >= range_min) & (rng <= range_max) & (ang >= angle_min) & (ang <= angle_max))
    ranges = np.full(n_bins, np.inf, dtype=np.float32)
    counts = np.zeros(n_bins, dtype=np.int32)
    if not ok.any():
        return ranges, counts
    inc = (angle_max - angle_min) / (n_bins - 1)
    idx = np.clip(((ang[ok] - angle_min) / inc).round().astype(np.int64), 0, n_bins - 1)
    np.minimum.at(ranges, idx, rng[ok].astype(np.float32))
    np.add.at(counts, idx, 1)
    return ranges, counts


def unknown_bins(depth, fx, cx, *, angle_min, angle_max, n_bins, frac=0.5):
    """Bool per bearing bin: True where most pixels have NO depth return (NaN or 0).

    Sensors report glass, black or shiny surfaces as NaN/0. That is 'unknown', not 'free', so such bins must
    not be published as a clear (inf) range or raytrace clearing would wipe a real obstacle. +inf is a valid
    'nothing within range' return and is NOT counted. Bearing is taken from the pixel column.
    """
    d = np.asarray(depth, dtype=np.float32)
    bad = np.isnan(d) | (d == 0.0)
    ang = np.arctan2(-(np.arange(d.shape[1]) - cx), fx)
    inc = (angle_max - angle_min) / (n_bins - 1)
    idx = np.clip(((ang - angle_min) / inc).round().astype(np.int64), 0, n_bins - 1)
    tot = np.zeros(n_bins)
    badc = np.zeros(n_bins)
    np.add.at(tot, idx, d.shape[0])
    np.add.at(badc, idx, bad.sum(axis=0))
    return (tot > 0) & (badc / np.maximum(tot, 1) > frac)


def decode_depth(data, width, height, step, encoding):
    """Raw sensor_msgs/Image bytes -> float32 metres (H, W), or None if unsupported."""
    if encoding == '32FC1':
        return np.frombuffer(data, dtype=np.float32).reshape(height, step // 4)[:, :width]
    if encoding in ('16UC1', 'mono16'):
        return np.frombuffer(data, dtype=np.uint16).reshape(height, step // 2)[:, :width] * 0.001
    return None


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, LaserScan

    class DepthToScan(Node):
        def __init__(self):
            super().__init__('depth_to_scan')
            p = self.declare_parameter
            p('depth_topic', 'camera/depth/image_raw')
            p('info_topic', 'camera/camera_info')
            p('scan_topic', 'scan_raw')
            p('scan_frame', 'base_link')   # bearings are computed in the base frame
            p('cam_height', 0.225)         # camera height above the FLOOR (0.15 + wheel radius 0.075)
            p('cam_x', 0.45)
            p('pitch', 0.0873)
            p('obstacle_min', 0.08)
            p('obstacle_max', 0.9)
            p('range_min', 0.25)
            p('range_max', 6.0)
            p('n_bins', 160)
            p('unknown_frac', 0.5)         # bin is 'unknown' (NaN) if more than this share of pixels has no return
            p('min_pixels', 3)             # bins with fewer hits are noise -> free
            self.info = None
            self.create_subscription(CameraInfo, self.get_parameter('info_topic').value,
                                     self._on_info, 1)
            self.create_subscription(Image, self.get_parameter('depth_topic').value,
                                     self._on_depth, qos_profile_sensor_data)
            self.pub = self.create_publisher(LaserScan, self.get_parameter('scan_topic').value,
                                             qos_profile_sensor_data)
            self.get_logger().info(
                f'depth_to_scan: {self.get_parameter("depth_topic").value} -> '
                f'{self.get_parameter("scan_topic").value} (frame {self.get_parameter("scan_frame").value})')
            self._n = 0

        def _on_info(self, msg):
            self.info = msg

        def _on_depth(self, msg):
            if self.info is None:
                return
            depth = decode_depth(bytes(msg.data), msg.width, msg.height, msg.step, msg.encoding)
            if depth is None:
                self.get_logger().warn(f'unsupported depth encoding {msg.encoding}',
                                       throttle_duration_sec=10.0)
                return
            g = self.get_parameter
            fx, fy, cx, cy = (self.info.k[0], self.info.k[4], self.info.k[2], self.info.k[5])
            half = math.atan2(msg.width / 2.0, fx)
            n = int(g('n_bins').value)
            ranges, counts = depth_to_ranges(
                depth, fx, fy, cx, cy, cam_height=g('cam_height').value, pitch=g('pitch').value, cam_x=g('cam_x').value,
                obstacle_min=g('obstacle_min').value, obstacle_max=g('obstacle_max').value,
                range_min=g('range_min').value, range_max=g('range_max').value,
                angle_min=-half, angle_max=half, n_bins=n)
            ranges[counts < int(g('min_pixels').value)] = math.inf
            unk = unknown_bins(depth, fx, cx, angle_min=-half, angle_max=half, n_bins=n,
                               frac=g('unknown_frac').value)
            ranges[unk & ~np.isfinite(ranges)] = math.nan     # unknown: neither marks nor clears in Nav2
            scan = LaserScan()
            scan.header = msg.header
            scan.header.frame_id = g('scan_frame').value
            scan.angle_min, scan.angle_max = -half, half
            scan.angle_increment = 2 * half / (n - 1)
            scan.range_min, scan.range_max = float(g('range_min').value), float(g('range_max').value)
            scan.ranges = ranges.tolist()
            self.pub.publish(scan)
            self._n += 1
            if self._n == 1 or self._n % 100 == 0:
                hit = int(np.isfinite(ranges).sum())
                nan = int(np.isnan(ranges).sum())
                invalid = float((np.isnan(depth) | (depth == 0)).mean())
                self.get_logger().info(f'scan #{self._n}: {hit}/{n} bins obstacle, {nan} unknown, {invalid:.0%} pixels without depth')

    rclpy.init()
    node = DepthToScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
