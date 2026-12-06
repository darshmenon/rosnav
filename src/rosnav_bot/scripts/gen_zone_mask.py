#!/usr/bin/env python3
"""Write a Nav2 keep-out mask from rectangles in the map frame (use with slam_nav.launch.py gs_keepout_mask:=)."""
import argparse
import math
import os
import xml.etree.ElementTree as ET

import numpy as np


def world_boxes(path):
    """Axis-aligned footprints (x0, x1, y0, y1) of the box and cylinder collisions in a world file."""
    def pose(e):
        p = e.find('pose')
        return [float(v) for v in p.text.split()] if p is not None else [0.0] * 6
    out = []
    for model in ET.parse(path).getroot().iter('model'):
        for link in model.findall('link'):
            for col in link.findall('collision'):
                a, b, c = pose(model), pose(link), pose(col)
                x, y, z, yaw = (a[i] + b[i] + c[i] for i in (0, 1, 2, 5))
                box, cyl = col.find('geometry/box/size'), col.find('geometry/cylinder')
                if box is not None:
                    sx, sy, sz = map(float, box.text.split())
                    if abs(math.sin(yaw)) > 0.7:
                        sx, sy = sy, sx
                elif cyl is not None:
                    sx = sy = 2 * float(cyl.find('radius').text)
                    sz = float(cyl.find('length').text)
                else:
                    continue
                if z + sz / 2 > 0.03:
                    out.append((x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2))
    return out


def tight_gaps(boxes, max_gap, min_gap=0.05, min_overlap=0.2):
    """Rectangles (x0, y0, x1, y1) between two obstacles that face each other closer than max_gap."""
    found = set()
    for a in boxes:
        for b in boxes:
            for axis in (0, 1):
                lo, other = 2 * axis, 2 - 2 * axis
                gap = b[lo] - a[lo + 1]
                s0, s1 = max(a[other], b[other]), min(a[other + 1], b[other + 1])
                if not (min_gap < gap <= max_gap and s1 - s0 >= min_overlap):
                    continue
                rect = (a[lo + 1], s0, b[lo], s1) if axis == 0 else (s0, a[lo + 1], s1, b[lo])
                cx, cy = (rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2
                if not any(o[0] < cx < o[1] and o[2] < cy < o[3] for o in boxes):
                    found.add(tuple(round(v, 3) for v in rect))
    return sorted(found)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', required=True, help='output prefix, e.g. maps/zones_hospital_keepout')
    ap.add_argument('--zone', action='append', default=[], metavar='X0,Y0,X1,Y1', help='map-frame rectangle (m)')
    ap.add_argument('--world', help='world file: also block every gap between obstacles up to --tight-gap')
    ap.add_argument('--spawn', default='0,0', help='robot spawn X,Y in the world (map origin), used with --world')
    ap.add_argument('--tight-gap', type=float, default=0.96, help='widest gap (m) treated as a dead pocket')
    ap.add_argument('--extent', default='-15,-15,15,15', help='mask extent X0,Y0,X1,Y1 (m)')
    ap.add_argument('--resolution', type=float, default=0.05)
    args = ap.parse_args()
    res = args.resolution
    x0, y0, x1, y1 = map(float, args.extent.split(','))
    width, height = round((x1 - x0) / res), round((y1 - y0) / res)
    grid = np.full((height, width), 254, dtype=np.uint8)
    zones = [tuple(map(float, z.split(','))) for z in args.zone]
    if args.world:
        sx, sy = map(float, args.spawn.split(','))
        zones += [(a - sx, b - sy, c - sx, d - sy)
                  for a, b, c, d in tight_gaps(world_boxes(args.world), args.tight_gap)]
    if not zones:
        ap.error('give --zone and/or --world')
    for zx0, zy0, zx1, zy1 in zones:
        cols = slice(max(0, round((zx0 - x0) / res)), max(0, round((zx1 - x0) / res)))
        rows = slice(max(0, round((y1 - zy1) / res)), max(0, round((y1 - zy0) / res)))
        grid[rows, cols] = 0
    with open(args.out + '.pgm', 'wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode() + grid.tobytes())
    with open(args.out + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(args.out)}.pgm\nmode: trinary\nresolution: {res}\n'
                f'origin: [{x0}, {y0}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    print(f'{args.out}.yaml: {len(zones)} zone(s), {int((grid == 0).sum())} keep-out cells')


if __name__ == '__main__':
    main()
