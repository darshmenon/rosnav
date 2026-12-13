#!/usr/bin/env python3
"""Drive a robot through WORLD-frame waypoints using the true Gazebo pose (no SLAM, no Nav2), logging true z.

Purpose: separate "can the robot physically climb this?" from "does the SLAM/Nav2 stack cope?". A demo/verification tool,
not navigation: it knows where it is. Writes <out> JSON with per-second (t, x, y, z, yaw) and per-waypoint results.

  python3 gt_waypoint_drive.py --world ramp_park --model diff_drive --out /tmp/gt_drive.json \
      --points "-3,-4.2, 4,-4.2, 15,-4.2" [--speed 0.25]
"""
import argparse
import json
import math
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import Twist


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', default='ramp_park'); ap.add_argument('--model', default='diff_drive')
    ap.add_argument('--points', required=True); ap.add_argument('--out', default='/tmp/gt_drive.json')
    ap.add_argument('--speed', type=float, default=0.25); ap.add_argument('--timeout', type=float, default=90.0)
    ap.add_argument('--tol', type=float, default=0.45)
    a = ap.parse_args()
    v = [float(x) for x in a.points.replace(' ', '').split(',') if x]
    wps = list(zip(v[0::2], v[1::2]))
    robot = {'p': (0.0, 0.0, 0.0), 'yaw': 0.0, 'ok': False}

    def pose_stream():
        pr = subprocess.Popen(['gz', 'topic', '-e', '-t', f'/world/{a.world}/pose/info'], stdout=subprocess.PIPE, text=True, bufsize=1)
        cur, blk, vals = None, None, {}

        def commit():
            if cur == a.model and vals:
                qx, qy, qz, qw = (vals.get('ox', 0.0), vals.get('oy', 0.0), vals.get('oz', 0.0), vals.get('ow', 1.0))
                robot['p'] = (vals.get('px', 0.0), vals.get('py', 0.0), vals.get('pz', 0.0))
                robot['yaw'] = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                robot['roll'] = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
                robot['pitch'] = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
                robot['ok'] = True
        for raw in pr.stdout:
            line = raw.strip()
            if raw.rstrip('\n') == '}':
                commit(); cur, blk, vals = None, None, {}
            elif line.startswith('name:'):
                commit(); cur = line.split('"')[1] if '"' in line else None; blk, vals = None, {}
            elif line.startswith('position {'):
                blk = 'p'
            elif line.startswith('orientation {'):
                blk = 'o'
            elif cur == a.model and blk and ':' in line:
                k, val = (x.strip() for x in line.split(':', 1))
                if k in ('x', 'y', 'z', 'w'):
                    try:
                        vals[blk + k] = float(val)
                    except ValueError:
                        pass
    threading.Thread(target=pose_stream, daemon=True).start()
    rclpy.init(); n = rclpy.create_node('gt_waypoint_drive'); pub = n.create_publisher(Twist, '/cmd_vel', 10)
    while not robot['ok']:
        time.sleep(0.2)
    log, res, t0, last = [], [], time.time(), 0.0
    for i, (wx, wy) in enumerate(wps):
        tw = time.time(); status = 'TIMEOUT'
        while time.time() - tw < a.timeout:
            x, y, z = robot['p']; yaw = robot['yaw']
            dx, dy = wx - x, wy - y
            if math.hypot(dx, dy) < a.tol:
                status = 'REACHED'; break
            err = math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw))
            m = Twist()
            m.angular.z = max(-0.8, min(0.8, 1.6 * err))
            m.linear.x = a.speed * max(0.0, math.cos(err)) if abs(err) < 1.0 else 0.0
            pub.publish(m)
            if time.time() - last >= 0.5:
                last = time.time(); log.append((round(time.time() - t0, 1), round(x, 3), round(y, 3), round(z, 3), round(yaw, 3), round(robot.get('roll', 0.0), 3), round(robot.get('pitch', 0.0), 3)))
            time.sleep(0.05)
        x, y, z = robot['p']
        res.append(dict(i=i, goal=[wx, wy], status=status, x=round(x, 2), y=round(y, 2), z=round(z, 3)))
        n.get_logger().info(str(res[-1]))
        json.dump(dict(waypoints=res, track=log), open(a.out, 'w'), indent=1)
    pub.publish(Twist())
    n.get_logger().info(f"SUMMARY {sum(r['status'] == 'REACHED' for r in res)}/{len(res)} reached; z max {max(r[3] for r in log):.3f}")
    rclpy.shutdown()


if __name__ == '__main__':
    main()
