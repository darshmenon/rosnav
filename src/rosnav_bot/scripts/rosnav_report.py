#!/usr/bin/env python3
"""One report card for a recorded run: motion, stalls, odometry drift, map growth, map/scan agreement and where to look first.

Usage (system python, ROS sourced, because it reads a rosbag2):
  source /opt/ros/humble/setup.bash
  /usr/bin/python3 scripts/rosnav_report.py BAG [--map maps/x.yaml] [--world W.world --spawn X Y YAW] [--md out.md] [--json out.json]

A section is left out when the bag lacks its topic:
  motion      /ground_truth or /gt_odom, else /odom
  stalls      needs /cmd_vel: commanded to move for --stall-s seconds while the pose stayed put
  drift       odometry against ground truth, both measured from their own first pose
  map         /map: known area over time and when it stopped growing
  scans       /scan against --map, or against the bag's last /map when no file is given
  slam_score  runs slam_score.py when --world and --spawn are given
The "look at first" list ranks the time windows: stalls, then the worst scan agreement, then the map plateau.
"""
import argparse
import json
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
import map_consistency as mc  # noqa: E402

GT_TOPICS = ('/ground_truth', '/gt_odom')


def path_length(poses):
    p = np.asarray(poses, float)
    return float(np.sum(np.hypot(*np.diff(p[:, :2], axis=0).T))) if len(p) > 1 else 0.0


def find_stalls(pose_t, poses, cmd_t, cmd, stall_s=5.0, move_m=0.05, turn_rad=0.15):
    """Windows [(start, end)] where a motion command was active but the pose stayed within move_m / turn_rad of the
    window start for at least stall_s. cmd = rows of (linear, angular); a command older than 1 s counts as none."""
    if not len(pose_t) or not len(cmd_t):
        return []
    stalls, start, anchor, last = [], None, None, None

    def close():
        if start is not None and last - start >= stall_s:
            stalls.append((start, last))

    for t, (x, y, yaw) in zip(pose_t, poses):
        i = mc.latest_index(cmd_t, t)
        active = i is not None and t - cmd_t[i] <= 1.0 and (abs(cmd[i][0]) > 0.03 or abs(cmd[i][1]) > 0.1)
        still = anchor is not None and math.hypot(x - anchor[0], y - anchor[1]) <= move_m \
            and abs(math.remainder(yaw - anchor[2], 2 * math.pi)) <= turn_rad
        if active and still:
            last = t
            continue
        close()
        start, anchor, last = (t, (x, y, yaw), t) if active else (None, None, None)
    close()
    return stalls


def _from_start(poses):
    p = np.asarray(poses, float)
    d, yaw = p[:, :2] - p[0, :2], p[0, 2]
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack((c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]))


def drift(odom_t, odom, gt_t, gt):
    """Position error of odometry against ground truth, each expressed in its own start frame."""
    if len(odom_t) < 2 or len(gt_t) < 2:
        return None
    o, g = _from_start(odom), _from_start(gt)
    keep = (np.asarray(gt_t) >= odom_t[0]) & (np.asarray(gt_t) <= odom_t[-1])
    if keep.sum() < 2:
        return None
    t = np.asarray(gt_t)[keep]
    err = np.hypot(np.interp(t, odom_t, o[:, 0]) - g[keep, 0], np.interp(t, odom_t, o[:, 1]) - g[keep, 1])
    dist = path_length(np.asarray(gt)[keep])
    return {'final_m': float(err[-1]), 'max_m': float(err.max()),
            'percent_of_path': float(100 * err[-1] / dist) if dist > 0.5 else None}


def growth(times, areas, min_gain=0.02):
    """Known area over time -> final area and the time after which it grew by less than min_gain of the final value."""
    if not times or len(set(areas)) == 1:        # no /map, or a static one
        return None
    final = areas[-1]
    done = next((t for t, a in zip(times, areas) if final - a <= min_gain * final), times[-1])
    return {'final_m2': float(final), 'stopped_growing_s': float(done - times[0]),
            'flat_tail_s': float(times[-1] - done)}


def grid_field(width, height, data, res, origin):
    """MapField from OccupancyGrid data (row 0 = bottom in the message, top in MapField)."""
    g = np.asarray(data, np.int16).reshape(height, width)[::-1]
    return mc.distance_field(g >= 65, res, (g >= 0) & (g < 25), origin)


def look_first(t0, stalls, buckets, map_growth, bucket_s):
    """Ranked list of (seconds from start, reason)."""
    out = [(a - t0, 'stalled for %.0f s while commanded to move' % (b - a))
           for a, b in sorted(stalls, key=lambda s: s[0] - s[1])[:3]]
    scored = [b for b in buckets if b['consistency_2'] is not None]
    if len(scored) > 2:
        worst = min(scored, key=lambda b: b['consistency_2'])
        typical = float(np.median([b['consistency_2'] for b in scored]))
        if typical - worst['consistency_2'] > 0.1:
            out.append((worst['t_bag'] - t0, 'scan agreement %.0f%% against a typical %.0f%% (%.0f s window)'
                        % (100 * worst['consistency_2'], 100 * typical, bucket_s)))
    if map_growth and map_growth['flat_tail_s'] > 60:
        out.append((map_growth['stopped_growing_s'], 'map stopped growing; %.0f s of the run added almost nothing'
                    % map_growth['flat_tail_s']))
    return out


# ---------------------------------------------------------------- bag I/O

def read_run(bag, cmd_topic):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    run = {'t0': None, 't1': None, 'odom': ([], []), 'gt': ([], []), 'cmd': ([], []), 'map': ([], []), 'last_map': None}
    gt_topic = next((t for t in GT_TOPICS if t in types), None)
    while r.has_next():
        topic, raw, ns = r.read_next()
        t = ns * 1e-9          # record time: one clock for every topic
        run['t0'] = t if run['t0'] is None else run['t0']
        run['t1'] = t
        if topic not in ('/odom', '/map', gt_topic, cmd_topic):
            continue
        m = deserialize_message(raw, get_message(types[topic]))
        if topic in ('/odom', gt_topic):
            p = m.pose.pose if hasattr(m, 'pose') else m.transforms[0].transform
            xy = p.position if hasattr(p, 'position') else p.translation
            q = p.orientation if hasattr(p, 'orientation') else p.rotation
            dst = run['odom' if topic == '/odom' else 'gt']
            dst[0].append(t)
            dst[1].append((xy.x, xy.y, mc._yaw(q)))
        elif topic == cmd_topic:
            v = m.twist if hasattr(m, 'twist') else m
            run['cmd'][0].append(t)
            run['cmd'][1].append((v.linear.x, v.angular.z))
        else:
            d = np.asarray(m.data, np.int8)
            run['map'][0].append(t)
            run['map'][1].append(float(np.sum(d >= 0)) * m.info.resolution ** 2)
            run['last_map'] = m
    return run


def scan_section(bag, map_yaml, last_map, every, bucket_s, t0):
    if map_yaml:
        occ, free, res, origin = mc.load_map(map_yaml)
        field, source = mc.distance_field(occ, res, free, origin), map_yaml
    elif last_map is not None:
        i = last_map.info
        field = grid_field(i.width, i.height, last_map.data, i.resolution, (i.origin.position.x, i.origin.position.y))
        source = 'last /map in the bag'
    else:
        return None, []
    origins = []
    items, skipped, total = mc.scan_points_from_bag(bag, '/scan', '/odom', every, 'tf', 1.0, origins)
    if not items:
        if total:
            print('WARNING: %d scans, none with a tf pose in the map frame' % total, file=sys.stderr)
        return None, []
    tot = mc.score_points(np.vstack([p for _, p in items]), field)
    parts = [mc.wall_residuals(o, p, field) for o, (_, p) in zip(origins, items)]
    walls = mc.wall_errors(tuple(np.concatenate(x) for x in zip(*parts)))
    buckets = mc.bucket_scores(items, field, bucket_s)
    for b in buckets:
        # scan stamps may be sim time; the offset from the first scan places the window on the bag clock
        b['t_bag'] = t0 + b['t0']
    return {'map': source, 'consistency_2': tot['consistency_2'], 'median_m': tot['median_m'], 'walls': walls}, buckets


def build_report(a):
    run = read_run(a.bag, a.cmd_topic)
    if run['t0'] is None:
        sys.exit('empty bag')
    t0 = run['t0']
    pose_t, pose = run['gt'] if run['gt'][0] else run['odom']
    rep = {'bag': a.bag, 'duration_s': run['t1'] - t0}
    if pose_t:
        rep['motion'] = {'source': 'ground truth' if run['gt'][0] else 'odometry', 'path_m': path_length(pose)}
    stalls = find_stalls(pose_t, pose, *run['cmd'], stall_s=a.stall_s)
    if run['cmd'][0] and pose_t:
        rep['stalls'] = {'count': len(stalls), 'total_s': float(sum(b - s for s, b in stalls))}
    d = drift(*run['odom'], *run['gt'])
    if d:
        rep['drift'] = d
    g = growth(*run['map'])
    if g:
        rep['map_growth'] = g
    scans, buckets = scan_section(a.bag, a.map, run['last_map'], a.every, a.bucket_s, t0)
    if scans:
        rep['scans'] = scans
    if a.world and a.spawn:
        p = subprocess.run([sys.executable, os.path.join(HERE, 'slam_score.py'), a.bag, '--world', a.world, '--spawn',
                            *map(str, a.spawn)], capture_output=True, text=True)
        rep['slam_score'] = {'exit': p.returncode, 'output': (p.stdout or p.stderr).strip().splitlines()[-8:]}
    rep['look_first'] = look_first(t0, stalls, buckets, g, a.bucket_s)
    return rep


def markdown(rep):
    f = mc.fmt
    lines = ['# Run report', '', '- Bag: %s' % rep['bag'], '- Duration: %.0f s' % rep['duration_s']]
    if 'motion' in rep:
        lines.append('- Path: %.1f m (%s)' % (rep['motion']['path_m'], rep['motion']['source']))
    if 'stalls' in rep:
        lines.append('- Stalls: %d, %.0f s in total' % (rep['stalls']['count'], rep['stalls']['total_s']))
    if 'drift' in rep:
        d = rep['drift']
        lines.append('- Odometry drift: final %.2f m, max %.2f m, %s%% of path'
                     % (d['final_m'], d['max_m'], f(d['percent_of_path'], '.1f')))
    if 'map_growth' in rep:
        g = rep['map_growth']
        lines.append('- Map: %.0f m2 known, stopped growing at %.0f s' % (g['final_m2'], g['stopped_growing_s']))
    if 'scans' in rep:
        s, w = rep['scans'], rep['scans']['walls']
        lines.append('- Scans against %s: %s within 2 cells, median %s m' % (s['map'], f(s['consistency_2'], '.1%'),
                                                                           f(s['median_m'], '.3f')))
        lines.append('- Walls: shift x %s y %s m, inflation %s m, spread %s m, thickness %s m'
                     % (f(w['shift_x_m'], '+.3f'), f(w['shift_y_m'], '+.3f'), f(w['inflation_m'], '+.3f'),
                        f(w['spread_m'], '.3f'), f(w['thickness_m'], '.3f')))
    if 'slam_score' in rep:
        lines += ['', '## Against the world file', ''] + ['    ' + x for x in rep['slam_score']['output']]
    lines += ['', '## Look at first', '']
    lines += ['%d. at %.0f s: %s' % (i + 1, t, why) for i, (t, why) in enumerate(rep['look_first'])] or ['Nothing stood out.']
    return '\n'.join(lines) + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag')
    ap.add_argument('--map', help='nav2 map .yaml to score the scans against (default: the last /map in the bag)')
    ap.add_argument('--world', help='world file, for slam_score')
    ap.add_argument('--spawn', nargs=3, type=float, metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--cmd-topic', default='/cmd_vel')
    ap.add_argument('--stall-s', type=float, default=5.0)
    ap.add_argument('--every', type=int, default=5, help='use every N-th scan')
    ap.add_argument('--bucket-s', type=float, default=10.0)
    ap.add_argument('--md')
    ap.add_argument('--json')
    a = ap.parse_args()
    try:
        import rosbag2_py  # noqa: F401
    except ImportError:
        if sys.executable != '/usr/bin/python3' and os.path.exists('/usr/bin/python3'):
            os.execv('/usr/bin/python3', ['/usr/bin/python3'] + sys.argv)
        raise
    rep = build_report(a)
    text = markdown(rep)
    print(text, end='')
    if a.md:
        open(a.md, 'w').write(text)
    if a.json:
        json.dump(rep, open(a.json, 'w'), indent=1)


if __name__ == '__main__':
    main()
