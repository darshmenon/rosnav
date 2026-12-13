#!/usr/bin/env python3
"""Headless terrain-navigation visualiser: renders to an mp4 (no RViz, no display).

Left panel : global /map, robot trail, current /plan, robot pose.
Right panel: /local_costmap/costmap (odom frame) with the terrain-blocked points from
             /points_traversability (red = blocked slope/rock, grey = driveable ground).
Frames are paced by SIM time (`period` sim seconds), so a loaded machine still gives an evenly timed video.
Also writes the final map as <out>/map.png.

  ros2 run rosnav_bot nav_terrain_viz.py --ros-args -p use_sim_time:=true -p duration:=120.0 -p out:=/tmp/viz
"""
import math
import os
import shutil
import subprocess

import matplotlib
matplotlib.use('Agg')
import mpl_toolkits  # noqa: E402  an old system mpl_toolkits can shadow the pip matplotlib's mplot3d: prefer the matching one
_mine = os.path.join(os.path.dirname(os.path.dirname(matplotlib.__file__)), 'mpl_toolkits')
if os.path.isdir(os.path.join(_mine, 'mplot3d')) and _mine not in mpl_toolkits.__path__:
    mpl_toolkits.__path__.insert(0, _mine)
from mpl_toolkits.mplot3d import Axes3D  # noqa: E402,F401
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Path  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import PointCloud2  # noqa: E402
from sensor_msgs_py import point_cloud2  # noqa: E402
from tf2_ros import Buffer, TransformListener  # noqa: E402


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def grid_img(g):
    a = np.array(g.data, dtype=np.int16).reshape(g.info.height, g.info.width)
    img = np.full(a.shape + (3,), 0.55)          # unknown: mid grey
    img[a == 0] = (0.96, 0.96, 0.94)             # free
    img[a >= 65] = (0.12, 0.12, 0.14)            # occupied
    ext = [g.info.origin.position.x, g.info.origin.position.x + g.info.width * g.info.resolution,
           g.info.origin.position.y, g.info.origin.position.y + g.info.height * g.info.resolution]
    return img, ext


class Viz(Node):
    def __init__(self):
        super().__init__('nav_terrain_viz')
        self.declare_parameter('duration', 120.0)   # sim seconds
        self.declare_parameter('period', 0.1)       # sim seconds per frame
        self.declare_parameter('out', '/tmp/nav_terrain_viz')
        self.declare_parameter('local3d', False)    # right panel as a 3D height view instead of the flat costmap
        self.local3d = bool(self.get_parameter('local3d').value)
        self.declare_parameter('local_range', 7.0)  # half-width (m) of the 3D terrain view
        self.local_range = float(self.get_parameter('local_range').value)
        self.duration = float(self.get_parameter('duration').value)
        self.period = float(self.get_parameter('period').value)
        self.out = self.get_parameter('out').value
        os.makedirs(os.path.join(self.out, 'frames'), exist_ok=True)
        for f in os.listdir(os.path.join(self.out, 'frames')):  # stale frames from an earlier, longer run would end up in the video
            if f.endswith('.png'):
                os.remove(os.path.join(self.out, 'frames', f))
        self.map = self.local = self.plan = self.pts = None
        self.trail = []
        self.n = 0
        self.t0 = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), tl)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: setattr(self, 'local', m), 5)
        self.create_subscription(Path, '/plan', lambda m: setattr(self, 'plan', m), 5)
        self.create_subscription(PointCloud2, '/points_traversability_risk', lambda m: setattr(self, 'pts', m),
                                 qos_profile_sensor_data)
        self.fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
        self.a1 = self.fig.add_subplot(121)
        self.a2 = self.fig.add_subplot(122, projection='3d') if self.local3d else self.fig.add_subplot(122)
        sm = plt.cm.ScalarMappable(norm=plt.Normalize(0.0, 1.0), cmap='turbo')  # one colourbar for the local panel (axes.clear() keeps it)
        cb = self.fig.colorbar(sm, ax=self.a2, fraction=0.046, pad=0.02)
        cb.set_label('terrain risk (slope / step vs limit)\n1.0 = blocked', fontsize=8)
        cb.ax.axhline(1.0, color='k', lw=1.5)
        self.timer = self.create_timer(self.period, self.tick)  # sim-time timer (use_sim_time)

    def pose(self, parent):
        try:
            t = self.tf.lookup_transform(parent, 'base_link', rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def draw_local3d(self, a2, po, pm):
        """Right panel in 3D: terrain points around the robot, z = terrain risk 0..1."""
        if self.pts is not None:
            try:
                p = point_cloud2.read_points(self.pts, field_names=('x', 'y', 'z'), skip_nans=True)
                z = np.clip(np.asarray(p['z'], dtype=float), 0.0, 1.0)
                c, s_ = math.cos(po[2]), math.sin(po[2])
                x, y = np.asarray(p['x'], dtype=float), np.asarray(p['y'], dtype=float)
                a2.scatter(po[0] + c * x - s_ * y, po[1] + s_ * x + c * y, z, c=z, cmap='turbo', vmin=0.0, vmax=1.0, s=6,
                           depthshade=False)
                a2.text2D(0.02, 0.95, f'{(z >= 1.0).mean() * 100:.0f}% of terrain blocked', transform=a2.transAxes, fontsize=9)
            except Exception:  # noqa: BLE001
                pass
        if self.plan and self.plan.poses:  # global plan: map frame -> odom frame via the robot's pose in both
            pp = np.array([[q.pose.position.x, q.pose.position.y] for q in self.plan.poses]) - np.array(pm[:2])
            d = po[2] - pm[2]
            c, s_ = math.cos(d), math.sin(d)
            gx, gy = po[0] + c * pp[:, 0] - s_ * pp[:, 1], po[1] + s_ * pp[:, 0] + c * pp[:, 1]
            a2.plot(gx, gy, np.full_like(gx, 0.02), color='#2ca02c', lw=3.5, label='global plan', zorder=10)
            a2.plot(gx[-1:], gy[-1:], [0.02], '*', color='#d62728', ms=14, label='goal', zorder=10)
            a2.legend(loc='upper right', fontsize=8)
        a2.scatter([po[0]], [po[1]], [0.0], color='#ff7f0e', s=90, marker='^', depthshade=False)
        r = self.local_range
        a2.set_xlim(po[0] - r, po[0] + r)
        a2.set_ylim(po[1] - r, po[1] + r)
        a2.set_zlim(0.0, 1.0)
        a2.set_box_aspect((1, 1, 0.5))
        a2.view_init(elev=32, azim=-120)
        a2.set_xlabel('x (m)', fontsize=8)
        a2.set_ylabel('y (m)', fontsize=8)
        a2.set_zlabel('risk', fontsize=8)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        if now - self.t0 > self.duration:
            self.finish()
            return
        pm, po = self.pose('map'), self.pose('odom')
        if self.map is None or pm is None or po is None:
            return
        self.trail.append(pm[:2])
        a1, a2 = self.a1, self.a2
        a1.clear()
        a2.clear()
        img, ext = grid_img(self.map)
        a1.imshow(img, origin='lower', extent=ext)
        if len(self.trail) > 1:
            tr = np.array(self.trail)
            a1.plot(tr[:, 0], tr[:, 1], '-', color='#1f77b4', lw=2, label='trail')
        if self.plan and self.plan.poses:
            pp = np.array([[p.pose.position.x, p.pose.position.y] for p in self.plan.poses])
            a1.plot(pp[:, 0], pp[:, 1], '-', color='#2ca02c', lw=2, label='plan')
            a1.plot(pp[-1, 0], pp[-1, 1], '*', color='#d62728', ms=14, label='goal')
        a1.plot(pm[0], pm[1], 'o', color='#ff7f0e', ms=9)
        a1.arrow(pm[0], pm[1], 0.8 * math.cos(pm[2]), 0.8 * math.sin(pm[2]), color='#ff7f0e', width=0.08)
        r = 8.0
        a1.set_xlim(pm[0] - r, pm[0] + r)
        a1.set_ylim(pm[1] - r * 0.9, pm[1] + r * 0.9)
        a1.set_title(f'global map  t={now - self.t0:5.1f}s', fontsize=11)
        a1.legend(loc='upper right', fontsize=8)
        a1.set_aspect('equal')

        if self.local3d:
            self.draw_local3d(a2, po, pm)
        elif self.local:
            a = np.array(self.local.data, dtype=np.int16).reshape(self.local.info.height, self.local.info.width)
            li = np.full(a.shape + (3,), 0.96)
            li[(a > 0) & (a < 99)] = (0.99, 0.85, 0.55)   # inflated
            li[a >= 99] = (0.75, 0.1, 0.1)                # lethal
            li[a < 0] = 0.6
            e = [self.local.info.origin.position.x, self.local.info.origin.position.x + self.local.info.width * self.local.info.resolution,
                 self.local.info.origin.position.y, self.local.info.origin.position.y + self.local.info.height * self.local.info.resolution]
            a2.imshow(li, origin='lower', extent=e)
        if self.pts is not None and not self.local3d:
            try:
                p = point_cloud2.read_points(self.pts, field_names=('x', 'y', 'z'), skip_nans=True)
                xy = np.column_stack([p['x'], p['y']]).astype(float)
                z = np.asarray(p['z'], dtype=float)
                blocked = z >= 1.0
                c, s = math.cos(po[2]), math.sin(po[2])
                wx = po[0] + c * xy[:, 0] - s * xy[:, 1]
                wy = po[1] + s * xy[:, 0] + c * xy[:, 1]
                a2.scatter(wx, wy, s=5, c=np.clip(z, 0.0, 1.0), cmap='turbo', vmin=0.0, vmax=1.0,
                           edgecolors=np.where(blocked, 'k', 'none'), linewidths=0.4)
                a2.text(0.02, 0.97, f'{blocked.mean() * 100:.0f}% of terrain blocked', transform=a2.transAxes,
                        va='top', fontsize=9, bbox=dict(fc='w', ec='none', alpha=0.8))
            except Exception:  # noqa: BLE001
                pass
        if not self.local3d:
            a2.plot(po[0], po[1], 'o', color='#ff7f0e', ms=9)
            a2.arrow(po[0], po[1], 0.5 * math.cos(po[2]), 0.5 * math.sin(po[2]), color='#ff7f0e', width=0.04)
            a2.set_xlim(po[0] - 3.0, po[0] + 3.0)
            a2.set_ylim(po[1] - 2.8, po[1] + 2.8)
        a2.set_title('local view: costmap (red = lethal, amber = inflated) + terrain risk', fontsize=10)
        if not self.local3d:
            a2.set_aspect('equal')
        self.fig.tight_layout()
        idx = int(round((now - self.t0) / self.period))
        fr = os.path.join(self.out, 'frames')
        if idx > self.n:  # one file per sim-time slot; repeat the new frame over slots skipped while rendering
            self.fig.savefig(os.path.join(fr, f'{self.n:05d}.png'))
            first = os.path.join(fr, f'{self.n:05d}.png')
            for k in range(self.n + 1, min(idx, self.n + 30)):
                shutil.copy(first, os.path.join(fr, f'{k:05d}.png'))
            self.n = min(idx, self.n + 30)

    def finish(self):
        self.timer.cancel()
        if self.map is not None:
            img, ext = grid_img(self.map)
            plt.figure(figsize=(8, 8))
            plt.imshow(img, origin='lower', extent=ext)
            if self.trail:
                tr = np.array(self.trail)
                plt.plot(tr[:, 0], tr[:, 1], '-', color='#1f77b4', lw=2)
            plt.title('map + driven path')
            plt.savefig(os.path.join(self.out, 'map.png'), dpi=120)
        fps = round(1.0 / self.period)
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(fps), '-i',
                        os.path.join(self.out, 'frames', '%05d.png'), '-c:v', 'libx264', '-crf', '17',
                        '-frames:v', str(max(self.n, 1)), '-pix_fmt', 'yuv420p',
                        os.path.join(self.out, 'nav_terrain_viz.mp4')])
        self.get_logger().info(f'{self.n} frames -> {self.out}/nav_terrain_viz.mp4')
        rclpy.shutdown()


def main():
    rclpy.init()
    rclpy.spin(Viz())


if __name__ == '__main__':
    main()
