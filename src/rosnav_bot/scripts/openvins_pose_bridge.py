#!/usr/bin/env python3
"""OpenVINS global pose -> map->odom bridge.

Pure logic (importable without rclpy):
  compose_map_to_odom(T_global_imu, T_imu_base, T_odom_base)
  covariance_ok(cov36, ...)
  MapOdomFilter: covariance gating, stale/hold/expiry, re-anchor on tracker reset
A thin rclpy node wraps it when rclpy is available.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from slam_bridge_common import (  # noqa: E402
    hold_decision, invert_transform, make_transform, transform_to_pose)

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from tf2_msgs.msg import TFMessage
    import tf2_ros
    _HAVE_RCLPY = True
except ImportError:  # pure-logic use / unit tests
    _HAVE_RCLPY = False


def compose_map_to_odom(T_global_imu, T_imu_base, T_odom_base):
    """map->odom = (map->imu)(imu->base)(odom->base)^-1, all 4x4."""
    T_map_base = np.asarray(T_global_imu) @ np.asarray(T_imu_base)
    return T_map_base @ invert_transform(np.asarray(T_odom_base))


def pose_jump(T_prev, T_new):
    """(translation m, rotation rad) between two 4x4 poses."""
    d = invert_transform(np.asarray(T_prev)) @ np.asarray(T_new)
    c = (np.trace(d[:3, :3]) - 1.0) / 2.0
    return float(np.linalg.norm(d[:3, 3])), float(np.arccos(np.clip(c, -1.0, 1.0)))


def covariance_ok(cov36, max_pos_var=0.25, max_rot_var=0.1, order='rot_pos'):
    """Gate a row-major 6x6 pose covariance. OpenVINS poseimu is rot-then-pos."""
    c = np.asarray(cov36, dtype=float).reshape(6, 6)
    if not np.all(np.isfinite(c)):
        return False
    rot, pos = (slice(0, 3), slice(3, 6)) if order == 'rot_pos' else (slice(3, 6), slice(0, 3))
    return bool(np.max(np.diag(c)[pos]) <= max_pos_var and np.max(np.diag(c)[rot]) <= max_rot_var)


class MapOdomFilter:
    """Turns tracker poses into a stable map->odom correction.

    update() feeds a pose (returns the published transform or None if gated).
    tick() gives the keepalive decision when no pose arrived.
    reset=True means the tracker re-initialised (its global frame is arbitrary
    again): the new raw correction is re-anchored onto the last published
    map->odom so the published transform has no discontinuity.
    """

    def __init__(self, stale_after_s=0.5, max_hold_s=5.0,
                 max_pos_var=0.25, max_rot_var=0.1, cov_order='rot_pos',
                 jump_threshold_m=1.0, jump_threshold_rad=0.5):
        self.stale_after_s, self.max_hold_s = stale_after_s, max_hold_s
        self.max_pos_var, self.max_rot_var, self.cov_order = max_pos_var, max_rot_var, cov_order
        self.jump_threshold_m, self.jump_threshold_rad = jump_threshold_m, jump_threshold_rad
        self.last_raw = None          # last raw (un-anchored) map->odom
        self.jumps = 0
        self.last_rx_s = None
        self.last_out = None          # last published map->odom
        self.offset = np.eye(4)       # re-anchor correction (left-multiplied)
        self.rejected = 0
        self.resets = 0

    def update(self, now_s, T_global_imu, T_imu_base, T_odom_base, cov36=None, reset=False):
        if cov36 is not None and not covariance_ok(
                cov36, self.max_pos_var, self.max_rot_var, self.cov_order):
            self.rejected += 1
            return None
        raw = compose_map_to_odom(T_global_imu, T_imu_base, T_odom_base)
        if not reset and self.last_raw is not None:
            # A tracker that silently re-initialised shows up as the raw
            # map->odom suddenly moving (odom->base is continuous).
            dt, dr = pose_jump(self.last_raw, raw)
            if dt > self.jump_threshold_m or dr > self.jump_threshold_rad:
                reset = True
                self.jumps += 1
        self.last_raw = raw
        if reset and self.last_out is not None:
            self.offset = self.last_out @ invert_transform(raw)
            self.resets += 1
        self.last_out = self.offset @ raw
        self.last_rx_s = now_s
        return self.last_out

    def tick(self, now_s):
        """-> (status, T or None); status in fresh/hold/expired/none."""
        if self.last_out is None:
            return 'none', None
        status = hold_decision(now_s, self.last_rx_s, self.stale_after_s, self.max_hold_s)
        return status, (None if status == 'expired' else self.last_out)


if _HAVE_RCLPY:
    class OpenVinsPoseBridge(Node):
        def __init__(self):
            super().__init__('openvins_pose_bridge')
            p = self.declare_parameter
            pose_topic = p('pose_topic', '/ov_msckf/poseimu').value
            self.map_frame = p('map_frame', 'map').value
            self.odom_frame = p('odom_frame', 'odom').value
            self.base_frame = p('base_frame', 'base_link').value
            self.imu_frame = p('imu_frame', 'imu_link').value
            self.filt = MapOdomFilter(
                p('stale_after_s', 0.5).value, p('max_hold_s', 5.0).value,
                p('max_pos_var', 0.25).value, p('max_rot_var', 0.1).value,
                jump_threshold_m=p('jump_threshold_m', 1.0).value,
                jump_threshold_rad=p('jump_threshold_rad', 0.5).value)
            self.tf_buf = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
            self.pub = self.create_publisher(TFMessage, '/tf', 10)
            self.create_subscription(PoseWithCovarianceStamped, pose_topic, self._on_pose, 10)
            self.create_timer(0.05, self._on_timer)

        def _now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def _lookup(self, target, source):
            t = self.tf_buf.lookup_transform(target, source, rclpy.time.Time()).transform
            return make_transform(
                (t.translation.x, t.translation.y, t.translation.z),
                (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))

        def _on_pose(self, msg):
            q, t = msg.pose.pose.orientation, msg.pose.pose.position
            try:
                T_imu_base = self._lookup(self.imu_frame, self.base_frame)
                T_odom_base = self._lookup(self.odom_frame, self.base_frame)
            except Exception as exc:  # noqa: BLE001 - tf not ready yet
                self.get_logger().warn(f'tf lookup failed: {exc}', throttle_duration_sec=2.0)
                return
            out = self.filt.update(
                self._now(), make_transform((t.x, t.y, t.z), (q.x, q.y, q.z, q.w)),
                T_imu_base, T_odom_base, list(msg.pose.covariance))
            if out is None:
                self.get_logger().warn('pose rejected: covariance too large',
                                       throttle_duration_sec=2.0)

        def _on_timer(self):
            status, T = self.filt.tick(self._now())
            if T is None:
                return
            (x, y, z), (qx, qy, qz, qw) = transform_to_pose(T)
            ts = TransformStamped()
            ts.header.stamp = self.get_clock().now().to_msg()
            ts.header.frame_id, ts.child_frame_id = self.map_frame, self.odom_frame
            ts.transform.translation.x, ts.transform.translation.y = x, y
            ts.transform.translation.z = z
            ts.transform.rotation.x, ts.transform.rotation.y = qx, qy
            ts.transform.rotation.z, ts.transform.rotation.w = qz, qw
            self.pub.publish(TFMessage(transforms=[ts]))


def main():
    if not _HAVE_RCLPY:
        raise SystemExit('rclpy not available')
    rclpy.init()
    node = OpenVinsPoseBridge()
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
