#!/usr/bin/env python3
"""Log the true world pose (x, y, z, yaw) of a Gazebo model to CSV from the gz pose stream (no ROS needed).

  python3 gz_pose_log.py --world rough_terrain --model diff_drive --out /tmp/path.csv [--seconds 600]
Columns: x,y,z,yaw,roll,pitch,t (wall seconds). Odometry has no real z on a heightmap, so the truth comes from gz.
"""
import argparse
import math
import subprocess
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', required=True); ap.add_argument('--model', default='diff_drive')
    ap.add_argument('--out', required=True); ap.add_argument('--seconds', type=float, default=600.0)
    ap.add_argument('--period', type=float, default=0.5)
    a = ap.parse_args()
    pr = subprocess.Popen(['gz', 'topic', '-e', '-t', f'/world/{a.world}/pose/info'], stdout=subprocess.PIPE, text=True, bufsize=1)
    cur, blk, vals, last, t0 = None, None, {}, 0.0, time.time()
    with open(a.out, 'w') as f:
        f.write('x,y,z,yaw,roll,pitch,t\n')
        def commit():
            nonlocal last
            if cur == a.model and vals and time.time() - last >= a.period:
                last = time.time()
                qx, qy, qz, qw = (vals.get('ox', 0.0), vals.get('oy', 0.0), vals.get('oz', 0.0), vals.get('ow', 1.0))
                yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
                pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
                f.write(f"{vals.get('px', 0.0):.3f},{vals.get('py', 0.0):.3f},{vals.get('pz', 0.0):.3f},{yaw:.3f},{roll:.3f},{pitch:.3f},{time.time() - t0:.1f}\n")
                f.flush()
        try:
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
                    k, v = (x.strip() for x in line.split(':', 1))
                    if k in ('x', 'y', 'z', 'w'):
                        try:
                            vals[blk + k] = float(v)
                        except ValueError:
                            pass
                if time.time() - t0 > a.seconds:
                    break
        except KeyboardInterrupt:
            pass
    pr.terminate()


if __name__ == '__main__':
    main()
