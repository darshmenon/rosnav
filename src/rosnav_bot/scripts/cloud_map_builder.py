#!/usr/bin/env python3
"""Build a 3D point map from our own SLAM run: accumulate /points in the map frame, voxel-downsample, save .ply + a render.

Each cloud is transformed with TF (map <- lidar frame) at its stamp, so the 3D map is only as good as the pose the stack
publishes (including z). Optionally also logs the true robot z (Gazebo ground truth via /gt_odom) next to the TF z so you
can see whether the stack tracks height at all.

  python3 cloud_map_builder.py --ros-args -p use_sim_time:=true -p duration:=300.0 -p out:=/tmp/map3d -p voxel:=0.1
Outputs <out>.ply (x y z, height-coloured), <out>_top.png / <out>_view.png, and <out>_zcheck.json (TF z vs true z).
"""
import json
import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener


def quat_to_mat(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def voxel_unique(p, v):
    k = np.floor(p / v).astype(np.int64)
    _, idx = np.unique(k, axis=0, return_index=True)
    return p[idx]


class Builder(Node):
    def __init__(self):
        super().__init__('cloud_map_builder')
        for k, d in (('duration', 300.0), ('voxel', 0.1), ('out', '/tmp/map3d'), ('topic', '/points'),
                     ('max_range', 12.0), ('every', 2), ('gt_topic', '/gt_odom')):
            self.declare_parameter(k, d)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.duration, self.voxel, self.out = float(g('duration')), float(g('voxel')), g('out')
        self.max_range, self.every = float(g('max_range')), int(g('every'))
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pts = np.empty((0, 3))
        self.n = 0
        self.t0 = None
        self.gt_z = None
        self.zlog = []
        self.create_subscription(PointCloud2, g('topic'), self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Odometry, g('gt_topic'), lambda m: setattr(self, 'gt_z', m.pose.pose.position.z),
                                 qos_profile_sensor_data)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cloud(self, msg):
        self.n += 1
        if self.n % self.every:
            return
        if self.t0 is None:
            self.t0 = self.now()
        if self.now() - self.t0 > self.duration:
            return
        try:
            t = self.tf.lookup_transform('map', msg.header.frame_id, rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return
        raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        p = np.column_stack([raw['x'], raw['y'], raw['z']]).astype(np.float64)
        p = p[np.hypot(p[:, 0], p[:, 1]) < self.max_range]
        q, tr = t.transform.rotation, t.transform.translation
        w = p @ quat_to_mat(q.x, q.y, q.z, q.w).T + np.array([tr.x, tr.y, tr.z])
        self.pts = voxel_unique(np.vstack([self.pts, w]), self.voxel)
        self.zlog.append((round(self.now() - self.t0, 1), round(tr.z, 3), None if self.gt_z is None else round(self.gt_z, 3)))

    def save(self):
        p = self.pts
        n = len(p)
        self.get_logger().info(f'{n} voxels ({self.voxel} m)')
        if n == 0:
            return
        z = p[:, 2]
        col = (255 * (z - z.min()) / max(np.ptp(z), 1e-6)).astype(np.uint8)
        with open(self.out + '.ply', 'w') as f:
            f.write(f'ply\nformat ascii 1.0\nelement vertex {n}\nproperty float x\nproperty float y\nproperty float z\n'
                    'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
            for (x, y, zz), c in zip(p, col):
                f.write(f'{x:.3f} {y:.3f} {zz:.3f} {c} {255 - c} 128\n')
        zl = [r for r in self.zlog if r[2] is not None]
        if zl:
            tfz = np.array([r[1] for r in zl]); gz = np.array([r[2] for r in zl])
            rep = dict(samples=len(zl), tf_z_range=[float(tfz.min()), float(tfz.max())],
                       true_z_range=[float(gz.min()), float(gz.max())],
                       true_z_span=float(np.ptp(gz)), tf_z_span=float(np.ptp(tfz)))
            json.dump(rep, open(self.out + '_zcheck.json', 'w'), indent=1)
            self.get_logger().info(f'z check: {rep}')
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(8, 8))
        sc = ax.scatter(p[:, 0], p[:, 1], c=z, s=1, cmap='terrain')
        ax.set_aspect('equal'); fig.colorbar(sc, label='height (m)'); ax.set_title(f'3D map, top view ({n} voxels)')
        fig.savefig(self.out + '_top.png', dpi=110)
        try:
            import os
            import mpl_toolkits
            mine = os.path.join(os.path.dirname(os.path.dirname(matplotlib.__file__)), 'mpl_toolkits')
            if os.path.isdir(os.path.join(mine, 'mplot3d')) and mine not in mpl_toolkits.__path__:
                mpl_toolkits.__path__.insert(0, mine)
            from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
            fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
            ax = fig.add_subplot(111, projection='3d')
            s = p if n < 60000 else p[np.random.default_rng(0).choice(n, 60000, replace=False)]
            ax.scatter(s[:, 0], s[:, 1], s[:, 2], c=s[:, 2], s=1, cmap='terrain')
            ax.set_box_aspect((np.ptp(s[:, 0]) or 1, np.ptp(s[:, 1]) or 1, max(np.ptp(s[:, 2]), 0.5) * 2))
            ax.view_init(elev=35, azim=-60)
            fig.savefig(self.out + '_view.png')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'3D view skipped: {e}')


def main():
    rclpy.init()
    b = Builder()
    import time
    t = time.time()
    try:
        while rclpy.ok() and (b.t0 is None or b.now() - b.t0 < b.duration) and time.time() - t < 3600:
            rclpy.spin_once(b, timeout_sec=0.2)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass  # INT/TERM: still save what we have
    b.save()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
