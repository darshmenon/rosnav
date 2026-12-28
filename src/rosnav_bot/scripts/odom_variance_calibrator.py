#!/usr/bin/env python3
"""Calibrate the odometry variance RTAB-Map should assume (odom_tf_linear_variance / _angular_).

RTAB-Map takes odometry from TF with a CONSTANT variance (default 0.001 = 3 cm sigma per link) and rejects any
loop closure whose largest link error exceeds RGBD/OptimizeMaxError (3) sigma. Wheel slip is bursty, so the
worst links, not the average drift, decide whether good closures get rejected (seen: one 9.8 cm link, ratio 3.09).

This tool measures the real per-link odometry error against a reference trajectory (the simulator's
/ground_truth, or a mocap / lidar-SLAM pose on a real robot) over short links the length RTAB-Map's nodes are
spaced, and recommends   variance = (q-quantile of link error / sigma_mult)^2   so that the quantile of links
sits exactly at the rejection threshold. Displacements are compared in the link-start body frame, so the
odometry and reference frames need not agree.

    ros2 run rosnav_bot odom_variance_calibrator.py --ros-args -p out:=/tmp/odom_var.yaml
"""
import math

import numpy as np


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def link_errors(est, ref, link_len=0.1, max_dt=0.05):
    """est, ref: arrays (N, 4) of t, x, y, yaw. -> (lin_err[m], ang_err[rad]) per link of ~link_len metres.

    Links are cut along the ESTIMATED path every `link_len` metres; ref poses are matched by nearest time.
    """
    est, ref = np.asarray(est, float), np.asarray(ref, float)
    if len(est) < 2 or len(ref) < 2:
        return np.array([]), np.array([])
    idx = np.searchsorted(ref[:, 0], est[:, 0]).clip(1, len(ref) - 1)
    near = np.where(np.abs(ref[idx - 1, 0] - est[:, 0]) <= np.abs(ref[idx, 0] - est[:, 0]), idx - 1, idx)
    ok = np.abs(ref[near, 0] - est[:, 0]) <= max_dt
    est, ref = est[ok], ref[near[ok]]
    if len(est) < 2:
        return np.array([]), np.array([])
    step = np.hypot(np.diff(est[:, 1]), np.diff(est[:, 2]))
    path = np.concatenate([[0.0], np.cumsum(step)])
    lin, ang = [], []
    i = 0
    while True:
        j = np.searchsorted(path, path[i] + link_len)
        if j >= len(path):
            break
        dv = []
        for p in (est, ref):
            c, s = math.cos(p[i, 3]), math.sin(p[i, 3])
            dx, dy = p[j, 1] - p[i, 1], p[j, 2] - p[i, 2]
            dv.append((c * dx + s * dy, -s * dx + c * dy, _wrap(p[j, 3] - p[i, 3])))
        lin.append(math.hypot(dv[0][0] - dv[1][0], dv[0][1] - dv[1][1]))
        ang.append(abs(_wrap(dv[0][2] - dv[1][2])))
        i = j
    return np.array(lin), np.array(ang)


def recommend_variance(errors, quantile=0.99, sigma_mult=3.0, floor=0.001, cap=0.1):
    """Variance (not sigma) that puts `quantile` of the link errors at `sigma_mult` sigma. NaN if no data."""
    e = np.asarray(errors, float)
    if e.size < 20:
        return float('nan')
    sigma = float(np.quantile(e, quantile)) / sigma_mult
    return float(np.clip(sigma * sigma, floor, cap))


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node

    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    class Calib(Node):
        def __init__(self):
            super().__init__('odom_variance_calibrator')
            for k, v in (('odom_topic', 'odom'), ('ref_topic', 'ground_truth'), ('link_len', 0.1),
                         ('quantile', 0.99), ('sigma_mult', 3.0), ('report_s', 30.0), ('out', '')):
                self.declare_parameter(k, v)
            self.est, self.ref = [], []
            self.create_subscription(Odometry, self.get_parameter('odom_topic').value, lambda m: self._add(self.est, m), 50)
            self.create_subscription(Odometry, self.get_parameter('ref_topic').value, lambda m: self._add(self.ref, m), 50)
            self.create_timer(float(self.get_parameter('report_s').value), self.report)
            self.get_logger().info(f'comparing {self.get_parameter("odom_topic").value} with '
                                   f'{self.get_parameter("ref_topic").value} over {self.get_parameter("link_len").value} m links')

        @staticmethod
        def _add(buf, m):
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            p = m.pose.pose
            buf.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))

        def report(self):
            g = lambda k: self.get_parameter(k).value  # noqa: E731
            lin, ang = link_errors(self.est, self.ref, float(g('link_len')))
            vl = recommend_variance(lin, float(g('quantile')), float(g('sigma_mult')))
            va = recommend_variance(ang, float(g('quantile')), float(g('sigma_mult')))
            if lin.size:
                self.get_logger().info(
                    f'{lin.size} links: linear err median {np.median(lin)*100:.1f} cm, p99 {np.quantile(lin, .99)*100:.1f} cm '
                    f'-> odom_tf_linear_variance {vl:.4f}; angular p99 {np.degrees(np.quantile(ang, .99)):.1f} deg '
                    f'-> odom_tf_angular_variance {va:.4f}')
            out = str(g('out'))
            if out and lin.size >= 20:
                with open(out, 'w') as f:
                    f.write(f'odom_tf_linear_variance: {vl:.5f}\nodom_tf_angular_variance: {va:.5f}\n'
                            f'links: {lin.size}\nquantile: {g("quantile")}\nlink_len_m: {g("link_len")}\n')

    rclpy.init()
    n = Calib()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        n.report()
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
