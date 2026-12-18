#!/usr/bin/env python3
"""
mesh_route.py — plan a route over the rough_terrain heightmap with mesh_navigation (Dijkstra mesh planner).

Builds a triangle mesh of the area (heightmap + rocks + tree trunks), runs mbf_mesh_nav on it, asks for a path,
and prints the path length, climb and steepest slope (also for the straight line, to compare) plus a waypoint
string for gt_waypoint_drive.py. Planning only: nothing here drives the robot.

Needs naturerobots/mesh_navigation (and mesh_tools, lvr2, move_base_flex) built in its own workspace and sourced:

  source ~/mesh_ws/install/setup.bash
  python3 mesh_route.py --goal=-4,-10                # writes into /tmp/mesh_route
  python3 gt_waypoint_drive.py --world rough_terrain --model diff_drive --points="<printed string>"

--no-plan only writes the mesh (no mesh_navigation needed). Set ROS_DOMAIN_ID to keep it away from a running sim.
"""
import argparse
import os
import re
import signal
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image

PKG = Path(__file__).resolve().parent.parent
WORLD = 'rough_terrain'
CELL = 0.15  # mesh resolution (m)
MARGIN = 8.0  # how far the mesh extends past start and goal (m)

PARAMS = """mbf_mesh_nav:
  ros__parameters:
    global_frame: map
    robot_frame: base_link
    planners: ['dijkstra']
    dijkstra:
      type: 'dijkstra_mesh_planner/DijkstraMeshPlanner'
    mesh_map:
      mesh_file: '{out}/mesh.ply'
      mesh_working_file: '{out}/mesh.h5'
      mesh_working_part: 'mesh'
      global_frame: map
      default_layer: 'final'
      layers: ['steepness', 'height_diff', 'combined', 'inflation', 'final']
      steepness:
        type: 'mesh_layers/SteepnessLayer'
        threshold: {steep}
      height_diff:
        type: 'mesh_layers/HeightDiffLayer'
        threshold: {hdiff}
      combined:
        type: 'mesh_layers/MaxCombinationLayer'
        inputs: ['steepness', 'height_diff']
      inflation:
        type: 'mesh_layers/InflationLayer'
        inputs: ['combined']
        inscribed_radius: 0.25
        inflation_radius: 0.5
      final:
        type: 'mesh_layers/MaxCombinationLayer'
        inputs: ['combined', 'inflation']
"""


class Ground:
    """Heightmap of the world, sampled the way Gazebo draws it (image row 0 is at +y)."""

    def __init__(self):
        sdf = (PKG / 'models' / WORLD / 'model.sdf').read_text()
        sx, sy, sz = map(float, re.search(r'<size>([\d.]+) ([\d.]+) ([\d.]+)</size>', sdf).groups())
        img = Image.open(PKG / 'models' / WORLD / 'materials' / 'textures' / 'height.png').convert('L')
        self.h = np.asarray(img, float)[::-1] / 255 * sz
        self.x = np.linspace(-sx / 2, sx / 2, self.h.shape[1])
        self.y = np.linspace(-sy / 2, sy / 2, self.h.shape[0])

    def grid(self, xs, ys):
        rows = np.array([np.interp(xs, self.x, row) for row in self.h])
        return np.array([np.interp(ys, self.y, col) for col in rows.T]).T

    def along(self, pts):
        """Bilinear ground height at each (x, y) of pts."""
        col = np.interp(pts[:, 0], self.x, np.arange(len(self.x)))
        row = np.interp(pts[:, 1], self.y, np.arange(len(self.y)))
        i = np.minimum(col.astype(int), len(self.x) - 2)
        j = np.minimum(row.astype(int), len(self.y) - 2)
        u, v, h = col - i, row - j, self.h
        return (h[j, i] * (1 - u) * (1 - v) + h[j, i + 1] * u * (1 - v)
                + h[j + 1, i] * (1 - u) * v + h[j + 1, i + 1] * u * v)


def write_mesh(ground, start, goal, path):
    lo = np.maximum(np.minimum(start, goal) - MARGIN, [ground.x[0], ground.y[0]])
    hi = np.minimum(np.maximum(start, goal) + MARGIN, [ground.x[-1], ground.y[-1]])
    xs, ys = np.arange(lo[0], hi[0] + 1e-6, CELL), np.arange(lo[1], hi[1] + 1e-6, CELL)
    z = ground.grid(xs, ys)
    gx, gy = np.meshgrid(xs, ys)
    world = (PKG / 'worlds' / f'{WORLD}.world').read_text()
    for kind, body in re.findall(r'<model name="(rock|tree)_\d+">(.*?)</model>', world, re.S):
        x, y, zc = map(float, re.search(r'<pose>([-\d.]+) ([-\d.]+) ([-\d.]+)', body).groups())
        r = float(re.search(r'<radius>([\d.]+)</radius>', body).group(1))
        d2 = (gx - x) ** 2 + (gy - y) ** 2
        if kind == 'rock':  # upper half of the sphere
            top = zc + np.sqrt(np.clip(r * r - d2, 0, None))
        else:  # trunk: a tall post the planner has to go round
            top = zc + 2.0
        z = np.where(d2 < r * r, np.maximum(z, top), z)
    ny, nx = z.shape
    a = (np.arange(ny - 1)[:, None] * nx + np.arange(nx - 1)[None, :]).ravel()
    faces = np.concatenate([np.stack([a, a + 1, a + nx + 1], 1), np.stack([a, a + nx + 1, a + nx], 1)])
    with open(path, 'w') as f:
        f.write(f'ply\nformat ascii 1.0\nelement vertex {nx * ny}\nproperty float x\nproperty float y\n'
                f'property float z\nelement face {len(faces)}\nproperty list uchar int vertex_indices\nend_header\n')
        np.savetxt(f, np.stack([gx.ravel(), gy.ravel(), z.ravel()], 1), fmt='%.4f')
        np.savetxt(f, faces, fmt='3 %d %d %d')
    print(f'mesh: {nx * ny} vertices, {len(faces)} faces, x [{xs[0]:.1f}, {xs[-1]:.1f}] y [{ys[0]:.1f}, {ys[-1]:.1f}]')


def resample(pts, spacing):
    """Points every `spacing` metres along a polyline, always ending on its last point."""
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1))])
    at = np.append(np.arange(spacing, s[-1] - spacing / 2, spacing), s[-1])
    return np.stack([np.interp(at, s, pts[:, 0]), np.interp(at, s, pts[:, 1])], 1)


def profile(ground, pts, window=0.5):
    """(length m, total climb m, steepest slope deg over `window` m) of the ground under a polyline."""
    fine = np.concatenate([[pts[0, :2]], resample(pts, 0.05)])
    length = float(np.linalg.norm(np.diff(fine, axis=0), axis=1).sum())
    z = ground.along(fine)
    climb = float(np.clip(np.diff(z), 0, None).sum())
    n = max(1, int(round(window / 0.05)))
    slope = np.degrees(np.arctan(np.abs(z[n:] - z[:-n]) / window)).max() if len(z) > n else 0.0
    return length, climb, float(slope)


def plan(out, ground, start, goal, steep, hdiff):
    try:
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from mbf_msgs.action import GetPath
        from rclpy.action import ActionClient
    except ImportError as exc:
        raise SystemExit(f'{exc}\nsource the mesh_navigation workspace first (or use --no-plan)')

    (out / 'params.yaml').write_text(PARAMS.format(out=out, steep=steep, hdiff=hdiff))
    (out / 'mesh.h5').unlink(missing_ok=True)  # cached layers of a previous mesh
    env = dict(os.environ)
    lib = os.path.expanduser('~/.local/lib')  # lvr2 may need a locally installed OpenCV
    env['LD_LIBRARY_PATH'] = f"{env.get('LD_LIBRARY_PATH', '')}:{lib}"
    log = open(out / 'mbf.log', 'w')
    procs = [subprocess.Popen(cmd, stdout=log, stderr=log, env=env, start_new_session=True) for cmd in (
        ['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '--frame-id', 'map', '--child-frame-id', 'base_link'],
        ['ros2', 'run', 'mbf_mesh_nav', 'mbf_mesh_nav', '--ros-args', '--params-file', str(out / 'params.yaml')])]

    def pose(p):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y = float(p[0]), float(p[1])
        msg.pose.position.z = float(ground.along(np.array([p]))[0])
        msg.pose.orientation.w = 1.0
        return msg

    try:
        rclpy.init()
        node = rclpy.create_node('mesh_route')
        client = ActionClient(node, GetPath, '/mbf_mesh_nav/get_path')
        if not client.wait_for_server(timeout_sec=240.0):
            raise SystemExit(f'mbf_mesh_nav did not start, see {out}/mbf.log')
        req = GetPath.Goal()
        req.use_start_pose, req.start_pose, req.target_pose, req.planner = True, pose(start), pose(goal), 'dijkstra'
        sent = client.send_goal_async(req)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=120.0)
        done = sent.result().get_result_async()
        rclpy.spin_until_future_complete(node, done, timeout_sec=120.0)
        res = done.result().result
        pts = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in res.path.poses])
        if len(pts) < 2:
            raise SystemExit(f'no path (outcome {res.outcome}: {res.message})')
        node.destroy_node()
        rclpy.shutdown()
        return pts
    finally:
        for p in procs:  # only the process groups started above
            try:
                os.killpg(p.pid, signal.SIGINT)
                p.wait(10)
            except ProcessLookupError:
                pass
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--goal', required=True, help='x,y in world frame')
    ap.add_argument('--start', default='0,0', help='x,y in world frame')
    ap.add_argument('--out', default='/tmp/mesh_route')
    ap.add_argument('--spacing', type=float, default=1.2, help='waypoint spacing (m)')
    ap.add_argument('--steep', type=float, default=0.43, help='steepness layer threshold (rad)')
    ap.add_argument('--hdiff', type=float, default=0.25, help='height-difference layer threshold (m)')
    ap.add_argument('--no-plan', action='store_true', help='only write the mesh')
    a = ap.parse_args()
    start, goal = (np.array([float(v) for v in s.split(',')]) for s in (a.start, a.goal))
    out = Path(a.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    ground = Ground()
    write_mesh(ground, start, goal, out / 'mesh.ply')
    if a.no_plan:
        return
    pts = plan(out, ground, start, goal, a.steep, a.hdiff)
    np.savetxt(out / 'path.csv', pts, delimiter=',', fmt='%.3f', header='x,y,z', comments='')
    rows = []
    for name, line in (('planned', pts[:, :2]), ('straight', np.array([start, goal]))):
        stats = profile(ground, line)
        rows.append('%s,%.2f,%.2f,%.1f' % ((name,) + stats))
        print('%-8s length %.1f m, climb %.2f m, steepest %.1f deg' % ((name,) + stats))
    (out / 'summary.csv').write_text('route,length_m,climb_m,steepest_deg\n' + '\n'.join(rows) + '\n')
    waypoints = ','.join(f'{x:.2f},{y:.2f}' for x, y in resample(pts, a.spacing))
    print(f'--points="{waypoints}"')


if __name__ == '__main__':
    main()
