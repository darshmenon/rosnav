#!/usr/bin/env python3
"""Offline comparison of exploration goal rules on a world file: ideal lidar and motion, no ROS, no Nav2.

It measures goal choice only (goals and metres to reach a coverage target), not whether a real
controller can drive there.
"""
import argparse
import heapq
import math
import os
import sys

import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
import gen_zone_mask  # noqa: E402
import viewpoint_planner as vp  # noqa: E402

RES = 0.1


def truth_grid(world):
    boxes = gen_zone_mask.world_boxes(world)
    x0, x1 = min(b[0] for b in boxes), max(b[1] for b in boxes)
    y0, y1 = min(b[2] for b in boxes), max(b[3] for b in boxes)
    grid = np.zeros((round((y1 - y0) / RES) + 1, round((x1 - x0) / RES) + 1), dtype=np.int16)
    for bx0, bx1, by0, by1 in boxes:
        grid[round((by0 - y0) / RES):round((by1 - y0) / RES) + 1,
             round((bx0 - x0) / RES):round((bx1 - x0) / RES) + 1] = 100
    return grid, (x0, y0)


def scan(truth, known, cell, range_cells, n_rays=360):
    h, w = truth.shape
    angles = np.linspace(0.0, 2.0 * math.pi, n_rays, endpoint=False)
    radii = np.arange(0, range_cells + 1)
    rows = np.clip(np.rint(cell[0] + np.outer(np.sin(angles), radii)).astype(int), 0, h - 1)
    cols = np.clip(np.rint(cell[1] + np.outer(np.cos(angles), radii)).astype(int), 0, w - 1)
    wall = truth[rows, cols] >= 50
    seen = ~np.logical_or.accumulate(wall, axis=1)
    seen |= wall & (np.cumsum(wall, axis=1) == 1)
    known[rows[seen], cols[seen]] = truth[rows[seen], cols[seen]]


def dijkstra(passable, start):
    h, w = passable.shape
    dist = np.full(passable.shape, np.inf)
    parent = {}
    dist[start] = 0.0
    queue = [(0.0, start)]
    while queue:
        d, (r, c) = heapq.heappop(queue)
        if d > dist[r, c]:
            continue
        for dr, dc, step in ((1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
                             (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and passable[nr, nc] and d + step * RES < dist[nr, nc]:
                dist[nr, nc] = d + step * RES
                parent[(nr, nc)] = (r, c)
                heapq.heappush(queue, (dist[nr, nc], (nr, nc)))
    return dist, parent


def explore(truth, start, policy, target=0.9, lidar_m=12.0, max_goals=150):
    lidar = round(lidar_m / RES)
    known = np.full(truth.shape, -1, dtype=np.int16)
    free_truth = ndimage.distance_transform_edt(truth < 50) * RES > 0.3
    labels, _ = ndimage.label(free_truth)
    reachable = labels == labels[start]
    # coverage = reachable floor that is known
    total = reachable.sum()
    cell, goals, metres, failed = start, 0, 0.0, set()
    scan(truth, known, cell, lidar)
    while goals < max_goals:
        if (known[reachable] == 0).sum() / total >= target:
            return goals, metres, True
        free = known == 0
        clearance = ndimage.distance_transform_edt(known < 50) * RES
        passable = free & (clearance > 0.3)
        passable[cell] = True
        dist, parent = dijkstra(passable, cell)
        frontier = free & ndimage.binary_dilation(known < 0)
        groups, n = ndimage.label(frontier, structure=np.ones((3, 3)))
        ok = np.argwhere(np.isfinite(dist) & (dist > 0.5))
        cands = []
        for k in range(1, n + 1):
            members = np.argwhere(groups == k)
            if len(members) < 5 or not len(ok):
                continue
            # the member nearest the mean: the mean itself can be far from a curved frontier
            centre = members[np.argmin(((members - members.mean(axis=0)) ** 2).sum(axis=1))]
            near = ok[np.argmin(((ok - centre) ** 2).sum(axis=1))]
            goal = (int(near[0]), int(near[1]))
            if goal not in failed and math.dist(goal, centre) * RES < 2.0:
                cands.append((goal, len(members) * RES, float(dist[goal])))
        if not cands:
            break
        cands = sorted(cands, key=lambda c: -c[1])[:20]
        if policy == 'nearest':
            goal = min(cands, key=lambda c: c[2])[0]
            view = None
        elif policy == 'utility':     # the builtin default: frontier size + 3*local unknown area - 3*path length
            def score(c):
                r, col = c[0]
                ring = (known[max(0, r - 5):r + 6, max(0, col - 5):col + 6] < 0).sum() * RES * RES
                return c[1] + 3.0 * ring - 3.0 * c[2]
            goal = max(cands, key=score)[0]
            view = None
        else:
            cells = [c[0] for c in cands]
            index, views = vp.pick(known, cells, [c[2] for c in cands],
                                   [(c[1] * RES, c[0] * RES) for c in cells], lidar, min_new=20)
            if index is None:
                index = int(np.argmin([c[2] for c in cands]))
            goal, view = cells[index], len(views[index])
        path = [goal]
        while path[-1] != cell:
            path.append(parent[path[-1]])
        path.reverse()
        goals += 1
        before = (known >= 0).sum()
        for step in range(1, len(path)):
            metres += math.dist(path[step - 1], path[step]) * RES
            cell = path[step]
            if step % 5 == 0 or step == len(path) - 1:
                scan(truth, known, cell, lidar)
                if policy == 'viewpoint+drop' and view and len(vp.visible_unknown(known, goal, lidar)) < 0.25 * view:
                    break
        if (known >= 0).sum() == before:
            failed.add(goal)
    return goals, metres, (known[reachable] == 0).sum() / total >= target


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--world', default=os.path.join(HERE, '..', 'worlds', 'hospital.world'))
    ap.add_argument('--target', type=float, default=0.9)
    ap.add_argument('--lidar', type=float, default=12.0)
    args = ap.parse_args()
    truth, (x0, y0) = truth_grid(args.world)
    starts = [(1.5, 1.0), (-8.0, 0.0), (9.0, -4.0), (-4.0, 5.0), (2.0, -4.0), (-10.0, -4.0)]
    results = {}
    print(f'{"start":>14s} ' + ' '.join(f'{p:>22s}' for p in ('nearest', 'utility', 'viewpoint', 'viewpoint+drop')))
    for sx, sy in starts:
        start = (round((sy - y0) / RES), round((sx - x0) / RES))
        row = []
        for policy in ('nearest', 'utility', 'viewpoint', 'viewpoint+drop'):
            goals, metres, reached = explore(truth, start, policy, args.target, args.lidar)
            results.setdefault(policy, []).append((goals, metres, reached))
            row.append(f'{goals:3d} goals {metres:6.1f} m{" " if reached else "*"}')
        print(f'{str((sx, sy)):>14s} ' + ' '.join(f'{c:>22s}' for c in row), flush=True)
    print('mean')
    for policy, rows in results.items():
        print(f'  {policy:15s} goals {np.mean([r[0] for r in rows]):5.1f}  metres {np.mean([r[1] for r in rows]):6.1f}  '
              f'reached target {sum(r[2] for r in rows)}/{len(rows)}')


if __name__ == '__main__':
    main()
