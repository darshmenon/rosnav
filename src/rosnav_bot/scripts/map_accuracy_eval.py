#!/usr/bin/env python3
"""Score a saved occupancy map against the ground-truth geometry of its Gazebo world.

Usage:
  python3 scripts/map_accuracy_eval.py --world worlds/multi_terrain.world \
      --map maps/map_multi_terrain.yaml [--out report.json] [--png overlay.png]

The world's <box>/<cylinder>/<sphere> collisions are rasterised onto a grid with the
same resolution/origin/size as the map, then compared on cells the map calls free or
occupied (unknown cells only count towards 'unknown_fraction').

Limitations / choices:
  * Ground-level obstacles only: a collision is kept if its world-z top is >= 0.05 m
    and its bottom is <= 1.5 m. <plane> ground, ceilings and tiny bumps are dropped.
  * Boxes use the exact rotated footprint (convex hull of the 8 projected corners), so
    yaw and tilts (ramps) are handled. Cylinders/spheres are footprints of a vertical
    disc (tilt ignored); the z-extent is centre +- half length / radius.
  * Ramps and stairs are traversable but still count as 'occupied' ground truth.
  * <heightmap>, <mesh>, <polyline>, <include> are NOT supported (listed in the report).
  * Everything is compared in the world frame; the map must be in that frame. A SLAM map is in the robot's start frame
    instead, so for any world with a non-trivial spawn pass --spawn X Y YAW (e.g. cafe: 0 -2 -1.57) and the world
    collisions are moved into the start frame first.
"""
import argparse, json, math, os, xml.etree.ElementTree as ET
import numpy as np
import yaml
from PIL import Image

Z_TOP_MIN, Z_BOT_MAX, TOL_CELLS = 0.05, 1.5, 2
SKIP_TILTED = False  # --ignore-tilted: skip boxes tilted about x/y (ramps are surfaces to drive on, not walls)
UNSUPPORTED = ("heightmap", "mesh", "polyline")


def pose_matrix(text):
    v = [float(t) for t in (text or "").split()] + [0.0] * 6
    x, y, z, r, p, w = v[:6]
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    R = np.array([[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr],
                  [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr],
                  [-sp, cp * sr, cp * cr]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, (x, y, z)
    return T


def hull(pts):
    pts = sorted(set(map(tuple, np.round(pts, 9))))
    if len(pts) < 3:
        return np.array(pts)
    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and (h[-1][0]-h[-2][0])*(p[1]-h[-2][1]) - (h[-1][1]-h[-2][1])*(p[0]-h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        return h[:-1]
    return np.array(half(pts) + half(pts[::-1]))


def collect_shapes(root):
    """Yield ('poly', Nx2 hull) / ('disc', cx, cy, r) for ground-level collisions; list unsupported."""
    shapes, unsupported = [], set()
    for model in root.iter("model"):
        mT = pose_matrix(model.findtext("pose"))
        for link in model.findall("link"):
            lT = mT @ pose_matrix(link.findtext("pose"))
            for col in link.findall("collision"):
                T = lT @ pose_matrix(col.findtext("pose"))
                geom = col.find("geometry")
                if geom is None:
                    continue
                for bad in UNSUPPORTED:
                    if geom.find(bad) is not None:
                        unsupported.add(bad)
                box, cyl, sph = geom.find("box"), geom.find("cylinder"), geom.find("sphere")
                if box is not None:
                    sx, sy, sz = [float(t) for t in box.findtext("size").split()]
                    c = np.array([[i*sx/2, j*sy/2, k*sz/2, 1] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)])
                    if SKIP_TILTED and (abs(T[2, 0]) > 0.1 or abs(T[2, 1]) > 0.1):
                        continue
                    w = (T @ c.T).T[:, :3]
                    if w[:, 2].max() >= Z_TOP_MIN and w[:, 2].min() <= Z_BOT_MAX:
                        shapes.append(("poly", hull(w[:, :2])))
                elif cyl is not None or sph is not None:
                    if cyl is not None:
                        r, half = float(cyl.findtext("radius")), float(cyl.findtext("length")) / 2
                    else:
                        r = half = float(sph.findtext("radius"))
                    z = T[2, 3]
                    if z + half >= Z_TOP_MIN and z - half <= Z_BOT_MAX:
                        shapes.append(("disc", T[0, 3], T[1, 3], r))
    return shapes, sorted(unsupported)


def rasterise(shapes, shape, res, origin):
    h, w = shape
    xs = origin[0] + (np.arange(w) + 0.5) * res
    ys = origin[1] + (h - 1 - np.arange(h) + 0.5) * res  # row 0 is the top (max y)
    gt = np.zeros(shape, bool)
    for s in shapes:
        if s[0] == "disc":
            _, cx, cy, r = s
            c0, c1 = np.searchsorted(xs, [cx - r - res, cx + r + res])
            r_idx = np.where((ys >= cy - r - res) & (ys <= cy + r + res))[0]
            if len(r_idx) == 0 or c1 <= c0:
                continue
            X, Y = np.meshgrid(xs[c0:c1], ys[r_idx])
            gt[r_idx[0]:r_idx[-1] + 1, c0:c1] |= (X - cx) ** 2 + (Y - cy) ** 2 <= r * r
            continue
        P = s[1]
        if len(P) < 3:
            continue
        c0, c1 = np.searchsorted(xs, [P[:, 0].min() - res, P[:, 0].max() + res])
        r_idx = np.where((ys >= P[:, 1].min() - res) & (ys <= P[:, 1].max() + res))[0]
        if len(r_idx) == 0 or c1 <= c0:
            continue
        X, Y = np.meshgrid(xs[c0:c1], ys[r_idx])
        inside = np.ones(X.shape, bool)
        for a, b in zip(P, np.roll(P, -1, axis=0)):  # hull is CCW
            inside &= (b[0]-a[0])*(Y-a[1]) - (b[1]-a[1])*(X-a[0]) >= -1e-9
        gt[r_idx[0]:r_idx[-1] + 1, c0:c1] |= inside
    return gt


def load_map(yaml_path):
    cfg = yaml.safe_load(open(yaml_path))
    img = np.asarray(Image.open(os.path.join(os.path.dirname(yaml_path), cfg["image"])).convert("L"), float)
    p = img / 255.0 if cfg.get("negate", 0) else (255.0 - img) / 255.0
    occ, free = p > cfg.get("occupied_thresh", 0.65), p < cfg.get("free_thresh", 0.25)
    if cfg.get("mode", "trinary") == "trinary":
        # Nav2's map_saver writes UNKNOWN as grey 205, which falls below free_thresh and would read as free: undo that
        unknown = np.abs(img - 205) <= 1
        occ, free = occ & ~unknown, free & ~unknown
    return occ, free, float(cfg["resolution"]), cfg["origin"][:2]


def dilate(m, n):
    out = m.copy()
    for dy in range(-n, n + 1):
        for dx in range(-n, n + 1):
            out |= np.roll(np.roll(m, dy, 0), dx, 1)
    return out


def shapes_to_start_frame(shapes, spawn):
    """Move ('poly', Nx2) / ('disc', cx, cy, r) shapes from the world frame into the robot start frame (x, y, yaw spawn)."""
    sx, sy, syaw = spawn
    c, s = math.cos(-syaw), math.sin(-syaw)

    def tf(x, y):
        dx, dy = x - sx, y - sy
        return c * dx - s * dy, s * dx + c * dy

    out = []
    for sh in shapes:
        if sh[0] == "poly":
            pts = np.asarray(sh[1], float)
            out.append(("poly", np.array([tf(x, y) for x, y in pts])))
        else:
            cx, cy = tf(sh[1], sh[2])
            out.append(("disc", cx, cy, sh[3]))
    return out


def evaluate(world_path, map_yaml, spawn=None):
    occ, free, res, origin = load_map(map_yaml)
    shapes, unsupported = collect_shapes(ET.parse(world_path).getroot())
    if spawn is not None:
        shapes = shapes_to_start_frame(shapes, spawn)
    gt = rasterise(shapes, occ.shape, res, origin)
    known = occ | free
    m, g = occ & known, gt & known
    tp, fp, fn = int((m & g).sum()), int((m & ~g).sum()), int((~m & g & known).sum())
    gtd = dilate(gt, TOL_CELLS) & known
    ratio = lambda a, b: a / b if b else None
    return dict(
        shapes=len(shapes), unsupported_geometry=unsupported, resolution=res, grid=list(occ.shape),
        occupied_precision=ratio(tp, tp + fp), occupied_recall=ratio(tp, tp + fn),
        occupied_iou=ratio(tp, tp + fp + fn), false_occupied_cells=fp, missed_obstacle_cells=fn,
        tolerance_precision=ratio(int((m & gtd).sum()), int(m.sum())),
        unknown_fraction=float((~known).mean()), gt_occupied_cells=int(gt.sum()), map_occupied_cells=int(occ.sum()),
    ), gt, occ


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--world", required=True); ap.add_argument("--map", required=True)
    ap.add_argument("--out"); ap.add_argument("--png")
    ap.add_argument("--ignore-tilted", action="store_true", help="skip tilted boxes such as ramps")
    ap.add_argument("--spawn", type=float, nargs=3, metavar=("X", "Y", "YAW"), default=None,
                    help="robot spawn pose in the world (m, m, rad); use it when the map is a SLAM map in the start frame")
    ap.add_argument("--min-top", type=float, default=None, help="only count collisions whose top is above this height (m); default 0.05")
    a = ap.parse_args()
    global SKIP_TILTED, Z_TOP_MIN
    SKIP_TILTED = a.ignore_tilted
    if a.min_top is not None:
        Z_TOP_MIN = a.min_top
    rep, gt, occ = evaluate(a.world, a.map, tuple(a.spawn) if a.spawn else None)
    for k, v in rep.items():
        print(f"{k:24s} {v:.4f}" if isinstance(v, float) else f"{k:24s} {v}")
    if rep["unsupported_geometry"]:
        print("WARNING: unsupported geometry skipped:", ", ".join(rep["unsupported_geometry"]))
    if a.out:
        json.dump(rep, open(a.out, "w"), indent=2)
    if a.png:
        rgb = np.zeros(gt.shape + (3,), np.uint8)
        rgb[gt, 0] = 255; rgb[occ, 1] = 255  # GT red, map green, both -> yellow
        Image.fromarray(rgb).save(a.png)


if __name__ == "__main__":
    main()
