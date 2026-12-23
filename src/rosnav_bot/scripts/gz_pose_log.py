#!/usr/bin/env python3
"""Log the true world pose (x, y, z, yaw) of a Gazebo model to CSV from the gz pose stream (no ROS needed).

  python3 gz_pose_log.py --world rough_terrain --model diff_drive --out /tmp/path.csv [--seconds 600]
Columns: x,y,z,yaw,roll,pitch,t (wall seconds since start),sim_t (sim time from the message header). Odometry has no real z on a heightmap, so the truth comes from gz.
"""
import argparse
import math
import subprocess
import time


def parse_poses(lines, model):
    """Parse `gz topic -e` text of a Pose_V. Yields (sim_t, vals) once per input line batch: vals holds px..ow for a
    finished `model` entry, else None (so the caller can still check its time limit). sim_t is the header stamp in
    seconds (protobuf text omits zero fields), None before the first header."""
    cur, blk, vals, sim_t, stamp = None, None, {}, None, None
    for raw in lines:
        line, done = raw.strip(), None
        top = raw.rstrip('\n')
        if top == 'header {':
            stamp = {'sec': 0.0, 'nsec': 0.0}
        elif top == '}':
            if stamp is not None:
                sim_t, stamp = stamp['sec'] + stamp['nsec'] * 1e-9, None
            elif cur == model and vals:
                done = vals
            cur, blk, vals = None, None, {}
        elif stamp is not None:
            k, _, v = line.partition(':')
            if k in stamp:
                stamp[k] = float(v)
        elif line.startswith('name:'):
            if cur == model and vals:
                done = vals
            cur, blk, vals = line.split('"')[1] if '"' in line else None, None, {}
        elif line.startswith('position {'):
            blk = 'p'
        elif line.startswith('orientation {'):
            blk = 'o'
        elif cur == model and blk and ':' in line:
            k, v = (x.strip() for x in line.split(':', 1))
            if k in ('x', 'y', 'z', 'w'):
                try:
                    vals[blk + k] = float(v)
                except ValueError:
                    pass
        yield sim_t, done


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', required=True); ap.add_argument('--model', default='diff_drive')
    ap.add_argument('--out', required=True); ap.add_argument('--seconds', type=float, default=600.0)
    ap.add_argument('--period', type=float, default=0.5)
    a = ap.parse_args()
    pr = subprocess.Popen(['gz', 'topic', '-e', '-t', f'/world/{a.world}/pose/info'], stdout=subprocess.PIPE, text=True, bufsize=1)
    last, t0 = 0.0, time.time()
    with open(a.out, 'w') as f:
        f.write('x,y,z,yaw,roll,pitch,t,sim_t\n')
        try:
            for sim_t, vals in parse_poses(pr.stdout, a.model):
                if vals is not None and time.time() - last >= a.period:
                    last = time.time()
                    qx, qy, qz, qw = (vals.get('ox', 0.0), vals.get('oy', 0.0), vals.get('oz', 0.0), vals.get('ow', 1.0))
                    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
                    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
                    f.write(f"{vals.get('px', 0.0):.3f},{vals.get('py', 0.0):.3f},{vals.get('pz', 0.0):.3f},{yaw:.3f},"
                            f"{roll:.3f},{pitch:.3f},{time.time() - t0:.1f},{'' if sim_t is None else f'{sim_t:.3f}'}\n")
                    f.flush()
                if time.time() - t0 > a.seconds:
                    break
        except KeyboardInterrupt:
            pass
    pr.terminate()


if __name__ == '__main__':
    main()
