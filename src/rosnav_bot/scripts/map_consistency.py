#!/usr/bin/env python3
"""Score a saved 2D map WITHOUT ground truth: do the robot's own laser scans agree with it?

Usage (system python, ROS sourced, because it reads a rosbag2):
  source /opt/ros/humble/setup.bash
  /usr/bin/python3 scripts/map_consistency.py --bag BAG --map maps/map_maze.yaml \
      [--pose-source tf|odom] [--max-tf-age 1.0] [--every 5] [--bucket-s 10] [--min-consistency 0.6] [--json out.json]

Every N-th /scan is moved into the map frame with the robot pose; each beam endpoint is looked up in a Euclidean
distance field of the map's occupied cells. Reported: share of endpoints within 1 and 2 cells of an occupied cell
('consistency'), median / p95 endpoint-to-wall distance, share landing in known-free cells (contradictions), share
outside the map, and the same numbers per time bucket (drift shows as consistency falling over time).
Wall errors (beams ray-cast into the map, those meeting a wall within --wall-gate of the measured range):
  * shift (dx, dy): systematic offset of the scanned surfaces from the map's walls;
  * inflation: how far the map's wall faces sit in front of the scanned surfaces, equal on all walls;
  * spread: robust std of what is left after shift and inflation (random error, e.g. smeared or doubled walls);
  * thickness: median thickness of the occupied band behind the face that was hit.
Idea: slamtk and 'On Measuring the Accuracy of SLAM Algorithms'.

Choices / limits:
  * Pose sources: `tf` = laser_frame -> map via /tf + /tf_static (latest sample at or before the scan stamp, 2D x/y/yaw
    only, mount tilt ignored; a scan whose newest sample is older than --max-tf-age, or that has none yet, is skipped). `odom` = /odom pose composed with the static base->laser chain; only meaningful when the
    map frame equals the odom frame (the map was built from the same start pose and the robot has not drifted).
  * Max-range / non-finite beams are dropped (they hit nothing). Endpoints outside the map count as inconsistent
    (not within tolerance) but are left out of the distance statistics.
  * Contradiction = endpoint cell is known free (the map's free mask, nav2 unknown grey 205 is not free).
  * The gate (--min-consistency) uses the 2-cell consistency of all scored endpoints.
  * A good map can still score low when the scans were taken with a poor pose; the score is of map+pose together.
"""
import argparse, bisect, json, math, os, sys
from collections import namedtuple

import numpy as np
import yaml
from PIL import Image

MapField = namedtuple('MapField', 'dist free res origin shape')   # dist in metres; arrays are image-oriented (row 0 = top)


def load_map(yaml_path):
    """Same convention as map_accuracy_eval.load_map: returns (occ, free, resolution, origin_xy), row 0 = top."""
    cfg = yaml.safe_load(open(yaml_path))
    img = np.asarray(Image.open(os.path.join(os.path.dirname(yaml_path), cfg["image"])).convert("L"), float)
    p = img / 255.0 if cfg.get("negate", 0) else (255.0 - img) / 255.0
    occ, free = p > cfg.get("occupied_thresh", 0.65), p < cfg.get("free_thresh", 0.25)
    if cfg.get("mode", "trinary") == "trinary":
        unknown = np.abs(img - 205) <= 1   # nav2 map_saver unknown grey
        occ, free = occ & ~unknown, free & ~unknown
    return occ, free, float(cfg["resolution"]), cfg["origin"][:2]


def distance_field(occ, res, free=None, origin=(0.0, 0.0)):
    """MapField: distance (m) from every cell to the nearest occupied cell. No occupied cell -> all inf."""
    from scipy.ndimage import distance_transform_edt
    if not occ.any():
        dist = np.full(occ.shape, np.inf)
    else:
        dist = distance_transform_edt(~occ) * res
    return MapField(dist, free if free is not None else np.zeros_like(occ), res, (float(origin[0]), float(origin[1])), occ.shape)


def scan_to_points(ranges, angle_min, angle_inc, range_min, range_max, pose):
    """Beam endpoints (Nx2) in the frame `pose` = (x, y, yaw) of the laser maps into. Drops nan/inf/out-of-range/max-range."""
    r = np.asarray(ranges, float)
    ang = angle_min + angle_inc * np.arange(r.size)
    ok = np.isfinite(r) & (r >= range_min) & (r < range_max * 0.999)
    r, ang = r[ok], ang[ok]
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = r * np.cos(ang), r * np.sin(ang)
    return np.column_stack((x + c * lx - s * ly, y + s * lx + c * ly))


def score_points(points, field, tol_cells=(1, 2)):
    """Score map-frame endpoints against a MapField. Returns a dict (n=0 -> all None)."""
    pts = np.asarray(points, float).reshape(-1, 2)
    n = len(pts)
    out = {'n': n, 'consistency_1': None, 'consistency_2': None, 'median_m': None, 'p95_m': None,
           'contradiction': None, 'outside': None}
    if n == 0:
        return out
    h, w = field.shape
    col = np.floor((pts[:, 0] - field.origin[0]) / field.res).astype(int)
    row = h - 1 - np.floor((pts[:, 1] - field.origin[1]) / field.res).astype(int)
    inside = (col >= 0) & (col < w) & (row >= 0) & (row < h)
    d = field.dist[row[inside], col[inside]]
    for k in tol_cells:
        out['consistency_%d' % k] = float(np.sum(d <= k * field.res + 1e-9) / n)   # outside points count as misses
    if d.size:
        fin = d[np.isfinite(d)]
        if fin.size:
            out['median_m'], out['p95_m'] = float(np.median(fin)), float(np.percentile(fin, 95))
    out['contradiction'] = float(np.sum(field.free[row[inside], col[inside]]) / n)
    out['outside'] = float(1 - inside.sum() / n)
    return out


def msd_mad(occ, ref_occ, res, origin=(0.0, 0.0), sensor_xy=(0.0, 0.0)):
    """Systematic displacement (MSD) and random thickening (MAD) of the occupied cells of `occ` against `ref_occ`.
    Liu, Radanovic, Ehinger, Khoshelham, ISPRS Archives XLIX-B2-2026 p. 477, eq. 13-16.
    d_i = s_i * distance from occupied cell i to the nearest reference occupied cell; s_i = -1 when cell i is nearer the
    sensor than that reference cell (obstacle moved toward the sensor), +1 when farther. MSD = mean d_i (metres; negative =
    inward, positive = outward). MAD = mean |d_i - MSD|; an indicator of thickening, not the wall thickness itself.
    Both maps are image-oriented (row 0 = top) on the same grid. Returns {'n', 'msd_m', 'mad_m'}; n = 0 or an empty
    reference gives None values. One sensor position: for a map built from several places, call per region."""
    from scipy.ndimage import distance_transform_edt
    occ, ref_occ = np.asarray(occ, bool), np.asarray(ref_occ, bool)
    out = {'n': int(occ.sum()), 'msd_m': None, 'mad_m': None}
    if not occ.any() or not ref_occ.any():
        return out
    dist, idx = distance_transform_edt(~ref_occ, return_indices=True)
    rows, cols = np.nonzero(occ)
    h = occ.shape[0]

    def xy(r, c):
        return (origin[0] + (c + 0.5) * res, origin[1] + (h - 1 - r + 0.5) * res)
    ex, ey = xy(rows, cols)
    nx, ny = xy(idx[0][rows, cols], idx[1][rows, cols])
    sign = np.sign(np.hypot(ex - sensor_xy[0], ey - sensor_xy[1]) - np.hypot(nx - sensor_xy[0], ny - sensor_xy[1]))
    d = sign * dist[rows, cols] * res
    msd = float(d.mean())
    out['msd_m'], out['mad_m'] = msd, float(np.abs(d - msd).mean())
    return out


def wall_residuals(origin, points, field, gate=0.3, max_thick=1.0):
    """Ray-cast each beam origin->endpoint into the map near the endpoint. Returns (q, normals, thickness), one row per
    beam whose first occupied cell is within `gate` m of the measured range: q = (measured - map range) along the wall
    normal (m), normals = unit vectors pointing into the wall, thickness (m, along the normal; capped at max_thick)."""
    from scipy.ndimage import gaussian_filter
    pts = np.asarray(points, float).reshape(-1, 2)
    o = np.asarray(origin, float)[:2]
    rng = np.linalg.norm(pts - o, axis=1)
    pts, rng = pts[rng > 1e-6], rng[rng > 1e-6]
    empty = (np.zeros(0), np.zeros((0, 2)), np.zeros(0))
    if not len(pts):
        return empty
    u = (pts - o) / rng[:, None]
    h, w = field.shape
    occ = field.dist == 0

    def cells(xy):
        col = np.floor((xy[..., 0] - field.origin[0]) / field.res).astype(int)
        row = h - 1 - np.floor((xy[..., 1] - field.origin[1]) / field.res).astype(int)
        return row, col, (col >= 0) & (col < w) & (row >= 0) & (row < h)

    step = field.res / 4.0
    offs = np.arange(-gate, gate + max_thick + step, step)
    t = np.maximum(rng[:, None] + offs[None, :], 0.0)
    row, col, inside = cells(o + t[:, :, None] * u[:, None, :])
    hit = np.zeros(t.shape, bool)
    hit[inside] = occ[row[inside], col[inside]]
    first = np.argmax(hit, axis=1)
    idx = np.arange(len(pts))
    # first == 0: the window starts inside a wall, so its face is unknown
    ok = hit.any(axis=1) & (first > 0) & (offs[first] <= gate + 1e-9)
    if not ok.any():
        return empty
    after = np.arange(t.shape[1])[None, :] >= first[:, None]
    gap = after & ~hit
    end = np.where(gap.any(axis=1), np.argmax(gap, axis=1), t.shape[1])
    face = t[idx, first] - step / 2.0          # the face lies between the last free and the first occupied sample
    length = (end - first) * step
    u, face, length, rng = u[ok], face[ok], length[ok], rng[ok]
    # normal from the gradient of the blurred occupancy, sampled just on the free side of the face
    blur = gaussian_filter(occ.astype(float), 1.5)
    grow, gcol = np.gradient(blur)
    r_, c_, in_ = cells(o + (face - field.res)[:, None] * u)
    n = np.zeros((len(u), 2))
    n[in_, 0], n[in_, 1] = gcol[r_[in_], c_[in_]], -grow[r_[in_], c_[in_]]
    mag = np.linalg.norm(n, axis=1)
    n /= np.maximum(mag, 1e-12)[:, None]
    cos = np.sum(n * u, axis=1)
    keep = (mag > 1e-6) & (cos > 0.5)          # drop grazing beams and corners with no clear normal
    return (rng[keep] - face[keep]) * cos[keep], n[keep], length[keep] * cos[keep]


def wall_errors(residuals, min_beams=30):
    """Split the residuals of wall_residuals() into q = inflation + normal . shift + noise (Huber-weighted fit).
    Shift and inflation are None when the wall directions seen cannot separate them (e.g. a single corridor)."""
    q, n, thick = residuals
    out = {'wall_beams': int(len(q)), 'shift_x_m': None, 'shift_y_m': None, 'inflation_m': None,
           'spread_m': None, 'thickness_m': None}
    if len(q) < min_beams:
        return out
    out['thickness_m'] = float(np.median(thick))
    A = np.column_stack((np.ones(len(q)), n))
    wgt = np.ones(len(q))
    for _ in range(8):
        sw = np.sqrt(wgt)
        sol = np.linalg.lstsq(A * sw[:, None], q * sw, rcond=None)[0]
        res = q - A @ sol
        scale = max(1.4826 * float(np.median(np.abs(res - np.median(res)))), 1e-3)
        wgt = np.minimum(1.0, 1.345 * scale / np.maximum(np.abs(res), 1e-12))
    out['spread_m'] = scale
    sv = np.linalg.svd(A, compute_uv=False)
    if sv[-1] / sv[0] > 0.15:
        out['inflation_m'], out['shift_x_m'], out['shift_y_m'] = (float(v) for v in sol)
    return out


def bucket_scores(items, field, bucket_s=10.0):
    """items = [(t_seconds, Nx2 map-frame points)]. Returns [{'t0': bucket start rel. to first item, **score_points}]."""
    if not items:
        return []
    t_first = min(t for t, _ in items)
    groups = {}
    for t, p in items:
        groups.setdefault(int((t - t_first) // bucket_s), []).append(np.asarray(p, float).reshape(-1, 2))
    res = []
    for b in sorted(groups):
        sc = score_points(np.vstack(groups[b]), field)
        sc['t0'] = b * bucket_s
        res.append(sc)
    return res


# ---------------------------------------------------------------- bag I/O (not unit tested)

def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


STATIC = -1e18   # stamp given to /tf_static samples: valid at any time


def latest_index(times, t, max_age=None):
    """Index of the newest sample usable at time t in sorted `times`, else None. A sample later than t is used only
    within max_age (start-up offset); a static sample never expires."""
    i = bisect.bisect_right(times, t) - 1
    if i < 0:
        return 0 if max_age is not None and times[0] - t <= max_age else None
    if max_age is not None and times[i] != STATIC and t - times[i] > max_age:
        return None
    return i


def _compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


class Tf2D:
    """Minimal 2D tf: edges[child] = (parent, [t...], [(x,y,yaw)...]); lookup uses latest_index()."""
    def __init__(self, max_age=None):
        self.edges, self.max_age = {}, max_age

    def add(self, parent, child, t, pose):
        e = self.edges.setdefault(child.lstrip('/'), [parent.lstrip('/'), [], []])
        e[1].append(t); e[2].append(pose)

    def finish(self):
        for e in self.edges.values():
            order = np.argsort(e[1], kind='stable')
            e[1] = [e[1][i] for i in order]; e[2] = [e[2][i] for i in order]

    def chain(self, frame, stop, t):
        """Pose of `frame` expressed in frame `stop` (walks child -> parent); None if no path."""
        pose, frame = (0.0, 0.0, 0.0), frame.lstrip('/')
        for _ in range(32):
            if frame == stop:
                return pose
            e = self.edges.get(frame)
            if e is None or not e[1]:
                return None
            i = latest_index(e[1], t, self.max_age)
            if i is None:
                return None
            pose, frame = _compose(e[2][i], pose), e[0]
        return None


def read_bag(bag, scan_topic, odom_topic, every, pose_source, max_age=1.0):
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    tf, scans, odom, k = Tf2D(max_age), [], ([], []), 0
    odom_child = None
    while r.has_next():
        tp, d, ns = r.read_next()
        if tp in ('/tf', '/tf_static'):
            for t in deserialize_message(d, TFMessage).transforms:
                st = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9 if tp == '/tf' else STATIC
                tr = t.transform.translation
                tf.add(t.header.frame_id, t.child_frame_id, st, (tr.x, tr.y, _yaw(t.transform.rotation)))
        elif tp == scan_topic:
            k += 1
            if (k - 1) % every == 0:
                m = deserialize_message(d, LaserScan)
                scans.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.header.frame_id,
                              np.array(m.ranges, np.float32), m.angle_min, m.angle_increment, m.range_min, m.range_max))
        elif tp == odom_topic and pose_source == 'odom':
            m = deserialize_message(d, Odometry)
            p = m.pose.pose
            odom[0].append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            odom[1].append((p.position.x, p.position.y, _yaw(p.orientation)))
            odom_child = m.child_frame_id
    tf.finish()
    return tf, scans, odom, odom_child, k


def scan_points_from_bag(bag, scan_topic, odom_topic, every, pose_source, max_age=1.0, origins=None):
    """If `origins` is a list, the sensor (x, y) of every returned item is appended to it."""
    tf, scans, odom, odom_child, total = read_bag(bag, scan_topic, odom_topic, every, pose_source, max_age)
    items, skipped, assumed = [], 0, set()
    base = (odom_child or 'base_link').lstrip('/')
    for t, frame, rng, amin, ainc, rmin, rmax in scans:
        if frame.lstrip('/') not in tf.edges and frame.lstrip('/') != base and base in tf.edges:
            frame = base          # no static laser mount in the bag (e.g. /tf_static not recorded): laser = base_link origin
            assumed.add(base)
        if pose_source == 'tf':
            pose = tf.chain(frame, 'map', t)
        else:
            if not odom[0]:
                sys.exit('no %s messages in the bag' % odom_topic)
            i = latest_index(odom[0], t, max_age)
            base_to_laser = tf.chain(frame, base, t)
            pose = None if i is None or base_to_laser is None else _compose(odom[1][i], base_to_laser)
        if pose is None:
            skipped += 1
            continue
        items.append((t, scan_to_points(rng, amin, ainc, rmin, rmax, pose)))
        if origins is not None:
            origins.append(pose[:2])
    if assumed:
        print('WARNING: scan frame has no tf chain in the bag; assumed the laser sits at %s origin' % ', '.join(map(str, assumed)),
              file=sys.stderr)
    return items, skipped, total


def fmt(v, spec):
    return 'n/a' if v is None else format(v, spec)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--bag', required=True)
    ap.add_argument('--map', required=True, help='nav2 map_server .yaml')
    ap.add_argument('--pose-source', choices=('tf', 'odom'), default='tf')
    ap.add_argument('--scan-topic', default='/scan')
    ap.add_argument('--odom-topic', default='/odom')
    ap.add_argument('--max-tf-age', type=float, default=1.0, help='skip a scan whose tf/odom sample is older than this (s)')
    ap.add_argument('--every', type=int, default=5, help='use every N-th scan')
    ap.add_argument('--bucket-s', type=float, default=10.0)
    ap.add_argument('--wall-gate', type=float, default=0.3, help='wall errors: max map-vs-scan range difference (m)')
    ap.add_argument('--min-consistency', type=float, default=0.0, help='exit 1 if 2-cell consistency is below this')
    ap.add_argument('--json', default=None, help='write the numbers here')
    a = ap.parse_args()
    try:
        import rosbag2_py  # noqa: F401
    except ImportError:
        if sys.executable != '/usr/bin/python3' and os.path.exists('/usr/bin/python3') and not os.environ.get('MAP_CONSISTENCY_REEXEC'):
            print('rosbag2_py not importable with %s; re-running with /usr/bin/python3' % sys.executable, file=sys.stderr)
            os.execve('/usr/bin/python3', ['/usr/bin/python3'] + sys.argv, dict(os.environ, MAP_CONSISTENCY_REEXEC='1'))
        raise
    occ, free, res, origin = load_map(a.map)
    field = distance_field(occ, res, free, origin)
    origins = []
    items, skipped, total = scan_points_from_bag(a.bag, a.scan_topic, a.odom_topic, max(a.every, 1), a.pose_source,
                                                 a.max_tf_age, origins)
    if not total:
        sys.exit('no %s messages in the bag' % a.scan_topic)
    if not items:
        sys.exit('%d scans read but none had a usable pose (%s source; no tf path to the map frame?)' % (len(items) + skipped, a.pose_source))
    tot = score_points(np.vstack([p for _, p in items]), field)
    buckets = bucket_scores(items, field, a.bucket_s)
    parts = [wall_residuals(o, p, field, a.wall_gate) for o, (_, p) in zip(origins, items)]
    walls = wall_errors(tuple(np.concatenate(x) for x in zip(*parts)))
    print('map %s (%d occupied cells) | bag %s | pose %s | %d scans used of %d (%d without pose)'
          % (a.map, int(occ.sum()), a.bag, a.pose_source, len(items), total, skipped))
    print('endpoints %d | within 1 cell %s | within 2 cells %s | median %s m | p95 %s m | in free cells %s | outside map %s'
          % (tot['n'], fmt(tot['consistency_1'], '.1%'), fmt(tot['consistency_2'], '.1%'), fmt(tot['median_m'], '.3f'),
             fmt(tot['p95_m'], '.3f'), fmt(tot['contradiction'], '.1%'), fmt(tot['outside'], '.1%')))
    print('walls: %d beams | shift x %s y %s m | inflation %s m | spread %s m | thickness %s m'
          % (walls['wall_beams'], fmt(walls['shift_x_m'], '+.3f'), fmt(walls['shift_y_m'], '+.3f'),
             fmt(walls['inflation_m'], '+.3f'), fmt(walls['spread_m'], '.3f'), fmt(walls['thickness_m'], '.3f')))
    print('%7s %7s %8s %8s %9s %8s %8s' % ('t0 [s]', 'n', 'cons1', 'cons2', 'median m', 'p95 m', 'free'))
    for b in buckets:
        print('%7.0f %7d %8s %8s %9s %8s %8s' % (b['t0'], b['n'], fmt(b['consistency_1'], '.1%'), fmt(b['consistency_2'], '.1%'),
              fmt(b['median_m'], '.3f'), fmt(b['p95_m'], '.3f'), fmt(b['contradiction'], '.1%')))
    if a.json:
        json.dump({'total': tot, 'walls': walls, 'buckets': buckets, 'scans_used': len(items), 'scans_total': total}, open(a.json, 'w'), indent=1)
    c2 = tot['consistency_2']
    ok = c2 is not None and c2 >= a.min_consistency
    print('PASS' if ok else 'FAIL', '(2-cell consistency %s, min %.2f)' % (fmt(c2, '.3f'), a.min_consistency))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
