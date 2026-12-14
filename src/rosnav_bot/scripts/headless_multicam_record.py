#!/usr/bin/env python3
"""Record a running HEADLESS Gazebo sim from several cameras that follow the robot.

No GUI and no ROS bridge: talks to gz-transport directly. Spawns static camera models, moves them
with /world/<w>/set_pose every frame from the robot's ground-truth pose, pipes each camera's frames
into ffmpeg (h264, crf 16): one separate mp4 per camera (add --composite for a 2x2 tile).

Cameras: chase (behind, 4 m, turns with the robot), top (nadir, 14 m), orbit (slow circle, 6 m), side (offset in the robot frame),
follow (behind and above, smoothed), iso / wide (fixed world-axes offset: follow the robot's position but do NOT rotate with it; best for showing navigation).

  python3 headless_multicam_record.py --world outdoor --model diff_drive --seconds 90 --out /tmp/rec

Run it with the same GZ_PARTITION / ROS_DOMAIN_ID as the sim. Needs the sim to be running with sensors
(headless `gz sim -s` is fine; the 3D lidar already needs the same ogre2 render path).
"""
import argparse
import os as _os
_os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION', 'python')  # gz msgs _pb2 clash with system protobuf; only tiny requests use it
import math
import os
import subprocess
import threading
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image as RosImage

CAM_SDF = """<sdf version='1.8'><model name='{name}'><static>true</static><link name='l'>
<sensor name='c' type='camera'><always_on>true</always_on><update_rate>{fps}</update_rate>
<topic>{topic}</topic><camera><horizontal_fov>{fov}</horizontal_fov>
<image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>
<clip><near>0.1</near><far>80</far></clip></camera></sensor></link></model></sdf>"""


def quat_look_at(src, dst):
    """Quaternion (x,y,z,w) of a camera at src looking at dst (camera x forward, z up)."""
    dx, dy, dz = dst[0] - src[0], dst[1] - src[1], dst[2] - src[2]
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    return (-sp * sy, sp * cy, cp * sy, cp * cy)


class Cam:
    def __init__(self, name, args, pose_fn):
        self.name, self.pose_fn = name, pose_fn
        self.topic = f'/mcam/{name}/image'
        self.w, self.h = args.width, args.height
        self.frames = 0
        self.last_idx = None
        self.ff = None
        self.path = os.path.join(args.out, f'{name}.mp4')
        self.args = args

    def start_ff(self):
        self.ff = subprocess.Popen(
            ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
             '-s', f'{self.w}x{self.h}', '-r', str(self.args.fps), '-i', '-',
             '-c:v', 'libx264', '-crf', '16', '-preset', 'medium', '-pix_fmt', 'yuv420p', self.path],
            stdin=subprocess.PIPE)

    def on_image(self, msg):
        """Write frames on a constant SIM-time grid (repeat to fill gaps, skip duplicates) so a loaded
        machine gives smooth, camera-synchronised video instead of stutter."""
        if msg.width != self.w or msg.height != self.h:
            return
        if self.ff is None:
            self.start_ff()
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        idx = int(round(t * self.args.fps))
        data = bytes(msg.data)
        try:
            if self.last_idx is None:
                self.last_idx = idx - 1
            if idx <= self.last_idx:
                return
            for _ in range(min(idx - self.last_idx, 20)):  # cap: a long stall is not worth minutes of repeats
                self.ff.stdin.write(data)
                self.frames += 1
            self.last_idx = idx
        except BrokenPipeError:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', default='outdoor')
    ap.add_argument('--model', default='diff_drive')
    ap.add_argument('--seconds', type=float, default=60.0, help='wall-clock seconds to record')
    ap.add_argument('--fps', type=int, default=20)
    ap.add_argument('--width', type=int, default=1920)
    ap.add_argument('--height', type=int, default=1080)
    ap.add_argument('--out', default='/tmp/multicam')
    ap.add_argument('--cams', default='chase,top,orbit,side')
    ap.add_argument('--composite', action='store_true', help='also tile the 4 cameras into one 2x2 video (off by default: one file per camera)')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    node = Node()
    rclpy.init()
    from rclpy.executors import MultiThreadedExecutor
    rnode = rclpy.create_node('multicam_record', parameter_overrides=[])
    robot = {'p': (0.0, 0.0, 0.0), 'yaw': 0.0, 'ok': False}

    def on_pose(msg):
        pp = msg.pose.pose
        robot['p'] = (pp.position.x, pp.position.y, pp.position.z)
        q = pp.orientation
        robot['yaw'] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        robot['ok'] = True

    procs = []

    def pose_stream():
        """Stream the world pose of the model from `gz topic -e` (odometry has no real z on a heightmap).
        Protobuf text omits zero-valued fields, so values are assigned by block (position / orientation) with 0 defaults."""
        pr = subprocess.Popen(['gz', 'topic', '-e', '-t', f'/world/{args.world}/pose/info'],
                              stdout=subprocess.PIPE, text=True, bufsize=1)
        procs.append(pr)
        cur, blk, vals = None, None, {}

        def commit():
            if cur == args.model and vals:
                qx, qy, qz, qw = (vals.get('ox', 0.0), vals.get('oy', 0.0), vals.get('oz', 0.0), vals.get('ow', 1.0))
                robot['p'] = (vals.get('px', 0.0), vals.get('py', 0.0), vals.get('pz', 0.0))
                robot['yaw'] = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                robot['ok'] = True

        for raw in pr.stdout:
            line = raw.strip()
            if raw.rstrip('\n') == '}':  # a top-level `pose { ... }` block closed: publish it now, not at the next name
                commit()
                cur, blk, vals = None, None, {}
            elif line.startswith('name:'):
                commit()
                cur = line.split('"')[1] if '"' in line else None
                blk, vals = None, {}
            elif line.startswith('position {'):
                blk = 'p'
            elif line.startswith('orientation {'):
                blk = 'o'
            elif cur == args.model and blk and ':' in line:
                k, v = (x.strip() for x in line.split(':', 1))
                if k in ('x', 'y', 'z', 'w'):
                    try:
                        vals[blk + k] = float(v)
                    except ValueError:
                        pass
    threading.Thread(target=pose_stream, daemon=True).start()

    t0 = time.time()

    def chase():
        x, y, z = robot['p']; a = robot['yaw']
        return (x - 4 * math.cos(a), y - 4 * math.sin(a), z + 2.5), (x, y, z + 0.3)

    def top():
        x, y, z = robot['p']
        return (x, y, z + 14.0), (x + 1e-3, y, z)

    def orbit():
        x, y, z = robot['p']; a = (time.time() - t0) * 0.25
        return (x + 6 * math.cos(a), y + 6 * math.sin(a), z + 3.0), (x, y, z + 0.3)

    def side():
        x, y, z = robot['p']; a = robot['yaw'] + math.pi / 2
        return (x + 5 * math.cos(a), y + 5 * math.sin(a), z + 1.6), (x, y, z + 0.3)

    lag = {}

    def follow():
        # elevated view from behind, like the Gazebo GUI's follow mode: heading and position are low-passed so it glides
        x, y, z = robot['p']; a = robot['yaw']
        px, py, pz, pa = lag.get('s', (x, y, z, a))
        k = 0.06
        px, py, pz = px + k * (x - px), py + k * (y - py), pz + k * (z - pz)
        pa += 0.4 * k * math.atan2(math.sin(a - pa), math.cos(a - pa))
        lag['s'] = (px, py, pz, pa)
        return ((px - 4.5 * math.cos(pa), py - 4.5 * math.sin(pa), pz + 3.0),
                (px + 3.0 * math.cos(pa), py + 3.0 * math.sin(pa), pz))  # look ahead so the horizon stays in frame

    def iso():
        # follows the robot's POSITION only (fixed world-axes offset), so the view does not spin when the robot turns
        x, y, z = robot['p']
        return (x - 4.5, y - 4.5, z + 3.5), (x, y, z + 0.2)

    def wide():
        x, y, z = robot['p']
        return (x - 9.0, y - 9.0, z + 7.0), (x, y, z)

    fns = {'chase': chase, 'top': top, 'orbit': orbit, 'side': side, 'iso': iso, 'wide': wide, 'follow': follow}
    cams = [Cam(n, args, fns[n]) for n in args.cams.split(',')]

    for c in cams:
        req = EntityFactory()
        req.sdf = CAM_SDF.format(name=f'mcam_{c.name}', topic=c.topic, fps=args.fps,
                                 fov={'top': 1.4, 'follow': 1.5}.get(c.name, 1.2), w=c.w, h=c.h)
        ok, rep = node.request(f'/world/{args.world}/create', req, EntityFactory, Boolean, 5000)
        print(f'spawn {c.name}: {ok and rep.data}')
        rnode.create_subscription(RosImage, c.topic, c.on_image, 10)

    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(rnode)
    threading.Thread(target=ex.spin, daemon=True).start()
    spec = [f'{c.topic}@sensor_msgs/msg/Image[gz.msgs.Image' for c in cams]
    bridge = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge'] + spec,
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    deadline = time.time() + 15
    while not robot['ok'] and time.time() < deadline:
        time.sleep(0.2)
    print('robot pose', robot)

    import signal

    def _stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _stop)  # `kill` must still finalise the mp4 files
    t_end = time.time() + args.seconds
    try:
        while time.time() < t_end:
            for c in cams:
                pos, tgt = c.pose_fn()
                q = quat_look_at(pos, tgt)
                req = Pose()
                req.name = f'mcam_{c.name}'
                req.position.x, req.position.y, req.position.z = pos
                req.orientation.x, req.orientation.y, req.orientation.z, req.orientation.w = q
                node.request(f'/world/{args.world}/set_pose', req, Pose, Boolean, 500)
            time.sleep(1.0 / args.fps)

    except KeyboardInterrupt:
        pass
    bridge.terminate()
    for pr in procs:
        pr.terminate()
    for c in cams:
        if c.ff:
            try:
                c.ff.stdin.close()
            except BrokenPipeError:
                pass
            c.ff.wait()
        print(f'{c.name}: {c.frames} frames -> {c.path}')

    files = [c.path for c in cams if os.path.isfile(c.path)]
    if args.composite and len(files) == 4:
        cmd = ['ffmpeg', '-y', '-loglevel', 'error']
        for f in files:
            cmd += ['-i', f]
        cmd += ['-filter_complex', '[0:v][1:v]hstack[a];[2:v][3:v]hstack[b];[a][b]vstack',
                '-c:v', 'libx264', '-crf', '17', '-pix_fmt', 'yuv420p', os.path.join(args.out, 'composite_2x2.mp4')]
        subprocess.run(cmd)
        print('composite ->', os.path.join(args.out, 'composite_2x2.mp4'))


if __name__ == '__main__':
    main()
