#!/usr/bin/env python3
"""slam_score: score a recorded SLAM run against the world's true geometry, independent of the live probe.

Why: the probe's 'err_vs_gt' froze mid-run (2026-12-03) and its reference map was missing most walls, so a good 3D map
was reported as a 55% fail. This reads a rosbag2 (/map, /ground_truth, /tf) and compares the last /map to walls rendered
from the world file by world_to_map.py.

  python3 slam_score.py BAG --world maze.world --spawn 1.5 1.0 0.0 [--min-travel 10] [--wall-pct 70] [--max-ghost N]
Reports: wall cells within 10 cm of a true wall (%), mean/median distance, ghost cells (>0.5 m / >1 m from any wall),
travelled distance from /ground_truth, longest gap in map->odom updates. PASS needs wall % >= --wall-pct, travel >=
--min-travel, ghost cells <= --max-ghost (if given), map->odom gap < --max-gap s.
Pure helpers (wall_metrics, path_length, max_gap) are unit-tested; bag reading needs ROS."""
from __future__ import annotations

import argparse
import math
import os
import re
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))


def wall_metrics(slam_pts, true_pts):
    """slam_pts, true_pts: (N,2) metres in the same frame. Distance of each SLAM wall cell to the nearest true wall cell."""
    from scipy.spatial import cKDTree
    d = cKDTree(np.asarray(true_pts, float)).query(np.asarray(slam_pts, float))[0]
    return dict(n=int(len(d)), within10_pct=float(100 * np.mean(d < 0.10)), mean_cm=float(100 * d.mean()),
                median_cm=float(100 * np.median(d)), ghost_05=int(np.sum(d > 0.5)), ghost_1=int(np.sum(d > 1.0)))


def path_length(xy):
    xy = np.asarray(xy, float)
    return float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1))) if len(xy) > 1 else 0.0


def max_gap(stamps):
    s = np.sort(np.asarray(stamps, float))
    return float(np.max(np.diff(s))) if len(s) > 1 else float('inf')


def _grid_points(m, occ=65):
    g = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
    ys, xs = np.nonzero(g >= occ)
    r = m.info.resolution
    return np.stack([m.info.origin.position.x + (xs + .5) * r, m.info.origin.position.y + (ys + .5) * r], 1)


def _truth_points(world, spawn, out):
    subprocess.run([sys.executable, os.path.join(HERE, 'world_to_map.py'), world, '--spawn', *map(str, spawn), '--out', out],
                   capture_output=True, check=True)
    raw = open(out + '.pgm', 'rb').read()
    mm = re.match(rb'P5\s+(\d+)\s+(\d+)\s+(\d+)\s', raw)
    w, h = int(mm[1]), int(mm[2])
    px = np.frombuffer(raw[mm.end():mm.end() + w * h], np.uint8).reshape(h, w)[::-1]
    y = open(out + '.yaml').read()
    ox, oy = map(float, re.search(r'origin:\s*\[([-\d.eE+]+),\s*([-\d.eE+]+)', y).groups())
    res = float(re.search(r'resolution:\s*([\d.eE+-]+)', y).group(1))
    ty, tx = np.nonzero(px < 50)
    return np.stack([ox + (tx + .5) * res, oy + (ty + .5) * res], 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--world', required=True)
    ap.add_argument('--spawn', nargs=3, type=float, required=True, metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--min-travel', type=float, default=10.0)
    ap.add_argument('--wall-pct', type=float, default=70.0)
    ap.add_argument('--max-ghost', type=int, default=None)
    ap.add_argument('--max-gap', type=float, default=2.0)
    ap.add_argument('--tmp', default='/tmp/slam_score_truth')
    a = ap.parse_args()
    try:
        import rosbag2_py
    except ImportError:
        # a venv python3 (e.g. a project .venv first on PATH) cannot see the ROS python packages; retry once with the
        # system interpreter that ROS Humble was built for
        if sys.executable != '/usr/bin/python3' and os.path.exists('/usr/bin/python3') and not os.environ.get('SLAM_SCORE_REEXEC'):
            print('rosbag2_py not importable with %s; re-running with /usr/bin/python3' % sys.executable, file=sys.stderr)
            os.execve('/usr/bin/python3', ['/usr/bin/python3'] + sys.argv, dict(os.environ, SLAM_SCORE_REEXEC='1'))
        raise
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    last_map, gt, mo = None, [], []
    while r.has_next():
        tp, d, ns = r.read_next()
        if tp == '/map':
            last_map = d
        elif tp == '/ground_truth':
            p = deserialize_message(d, Odometry).pose.pose.position
            gt.append((p.x, p.y))
        elif tp == '/tf':
            if any(t.header.frame_id == 'map' and t.child_frame_id == 'odom' for t in deserialize_message(d, TFMessage).transforms):
                mo.append(ns / 1e9)
    if last_map is None:
        sys.exit('no /map in the bag')
    wm = wall_metrics(_grid_points(deserialize_message(last_map, OccupancyGrid)), _truth_points(a.world, a.spawn, a.tmp))
    travel, gap = path_length(gt), max_gap(mo)
    print(f"walls within 10 cm {wm['within10_pct']:.0f}%  mean {wm['mean_cm']:.1f} cm  median {wm['median_cm']:.1f} cm  "
          f"ghost >0.5 m {wm['ghost_05']}  >1 m {wm['ghost_1']}  travel {travel:.1f} m  longest map->odom gap {gap:.2f} s")
    ok = (wm['within10_pct'] >= a.wall_pct and travel >= a.min_travel and gap < a.max_gap
          and (a.max_ghost is None or wm['ghost_05'] <= a.max_ghost))
    print('PASS' if ok else 'FAIL' if travel >= a.min_travel else 'INVALID (travel too short)')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
