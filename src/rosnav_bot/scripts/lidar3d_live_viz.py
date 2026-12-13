#!/usr/bin/env python3
"""Live 3D view: the growing 3D lidar map (height-coloured), the current scan (red), robot pose + trail, and a height strip.

Frames are paced by sim time (gap-filled) so the video plays at real speed; fixed camera (no spinning) centred on the robot.
  python3 lidar3d_live_viz.py --ros-args -p use_sim_time:=true -p duration:=300.0 -p out:=/tmp/l3d -p period:=0.5
Writes <out>/frames/*.png and <out>/lidar3d_live.mp4 (ffmpeg, -frames:v bounded) plus <out>/final.png.
"""
import math
import os
import subprocess

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import mpl_toolkits  # noqa: E402

_mine = os.path.join(os.path.dirname(os.path.dirname(matplotlib.__file__)), 'mpl_toolkits')
if os.path.isdir(os.path.join(_mine, 'mplot3d')) and _mine not in mpl_toolkits.__path__:
    mpl_toolkits.__path__.insert(0, _mine)
import sys  # noqa: E402
for _m in [m for m in sys.modules if m.startswith('mpl_toolkits.mplot3d')]:
    del sys.modules[_m]  # a system copy may already be imported (older matplotlib): reload the matching one
from mpl_toolkits.mplot3d import Axes3D  # noqa: E402
matplotlib.projections.register_projection(Axes3D)


def qmat(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Viz(Node):
    def __init__(self):
        super().__init__('lidar3d_live_viz')
        for k, d in (('duration', 300.0), ('period', 0.5), ('out', '/tmp/l3d'), ('topic', '/points'),
                     ('voxel', 0.15), ('max_range', 12.0), ('view_radius', 9.0), ('base_frame', 'base_link')):
            self.declare_parameter(k, d)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.duration, self.period, self.out = float(g('duration')), float(g('period')), g('out')
        self.voxel, self.max_range, self.R, self.base = float(g('voxel')), float(g('max_range')), float(g('view_radius')), g('base_frame')
        os.makedirs(self.out + '/frames', exist_ok=True)
        for f in os.listdir(self.out + '/frames'):
            os.remove(os.path.join(self.out, 'frames', f))
        self.tf = Buffer(); TransformListener(self.tf, self)
        self.keys = {}
        self.scan = np.empty((0, 3))
        self.trail = []
        self.pose = None
        self.t0 = None
        self.next_t = None
        self.nframe = 0
        self.zmin, self.zmax = 1e9, -1e9
        self.create_subscription(PointCloud2, g('topic'), self.on_cloud, qos_profile_sensor_data)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cloud(self, msg):
        try:
            t = self.tf.lookup_transform('map', msg.header.frame_id, rclpy.time.Time())
            b = self.tf.lookup_transform('map', self.base, rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return
        raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        p = np.column_stack([raw['x'], raw['y'], raw['z']]).astype(np.float64)
        p = p[np.hypot(p[:, 0], p[:, 1]) < self.max_range]
        q, tr = t.transform.rotation, t.transform.translation
        w = p @ qmat(q.x, q.y, q.z, q.w).T + np.array([tr.x, tr.y, tr.z])
        self.scan = w
        k = np.floor(w / self.voxel).astype(np.int64)
        for kk, pt in zip(map(tuple, k), w):
            self.keys.setdefault(kk, pt)
        bt, bq = b.transform.translation, b.transform.rotation
        self.pose = (bt.x, bt.y, bt.z, math.atan2(2 * (bq.w * bq.z + bq.x * bq.y), 1 - 2 * (bq.y ** 2 + bq.z ** 2)))
        self.trail.append(self.pose[:3])
        if len(w):
            self.zmin, self.zmax = min(self.zmin, w[:, 2].min()), max(self.zmax, w[:, 2].max())
        s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = s; self.next_t = s
        while s >= self.next_t and self.next_t - self.t0 <= self.duration:  # gap-fill: one frame per period of sim time
            self.render()
            self.next_t += self.period

    def render(self, final=False):
        if self.pose is None or not self.keys:
            return
        x, y, z, yaw = self.pose
        m = np.array(list(self.keys.values()))
        near = (np.abs(m[:, 0] - x) < self.R) & (np.abs(m[:, 1] - y) < self.R)
        m = m[near]
        if len(m) > 25000:
            m = m[np.random.default_rng(0).choice(len(m), 25000, replace=False)]
        fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
        ax = fig.add_subplot(111, projection='3d')
        ax.scatter(m[:, 0], m[:, 1], m[:, 2], c=m[:, 2], s=2, cmap='terrain', vmin=self.zmin, vmax=max(self.zmax, self.zmin + 1))
        sc = self.scan
        sc = sc[(np.abs(sc[:, 0] - x) < self.R) & (np.abs(sc[:, 1] - y) < self.R)]
        ax.scatter(sc[:, 0], sc[:, 1], sc[:, 2], c='red', s=3)
        tr = np.array(self.trail)
        ax.plot(tr[:, 0], tr[:, 1], tr[:, 2], c='black', lw=2)
        ax.quiver(x, y, z + 0.1, math.cos(yaw), math.sin(yaw), 0, length=1.2, color='blue', lw=3)
        ax.scatter([x], [y], [z + 0.1], c='blue', s=80, marker='o')
        ax.set_xlim(x - self.R, x + self.R); ax.set_ylim(y - self.R, y + self.R)
        ax.set_zlim(self.zmin, self.zmin + max(self.zmax - self.zmin, 1.0) * 2.2)
        ax.set_box_aspect((1, 1, 0.5)); ax.view_init(elev=32, azim=-55)
        ax.set_title(f'3D lidar map  t={0 if self.t0 is None else self.next_t - self.t0:5.0f}s   robot z={z:+.2f} m   '
                     f'map {len(self.keys)} voxels   (red = live scan)')
        ax.set_xlabel('x'); ax.set_ylabel('y'); ax.set_zlabel('z')
        fig.tight_layout()
        fig.savefig(self.out + ('/final.png' if final else f'/frames/{self.nframe:05d}.png'))
        plt.close(fig)
        self.nframe += 1


def main():
    import time
    rclpy.init()
    v = Viz()
    t = time.time()
    try:
        while rclpy.ok() and (v.t0 is None or v.next_t - v.t0 <= v.duration) and time.time() - t < 7200:
            rclpy.spin_once(v, timeout_sec=0.2)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass  # INT/TERM: still write final.png + encode
    v.render(final=True)
    n = len(os.listdir(v.out + '/frames'))
    if n:
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(round(1 / v.period)), '-i', v.out + '/frames/%05d.png',
                        '-frames:v', str(n), '-c:v', 'libx264', '-pix_fmt', 'yuv420p', v.out + '/lidar3d_live.mp4'])
    v.get_logger().info(f'{n} frames -> {v.out}/lidar3d_live.mp4')
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
