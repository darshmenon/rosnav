"""Pick exploration goals by what they would newly see, and in what order to visit them.

Pure numpy, no ROS. Grid values follow OccupancyGrid: -1 unknown, 0..49 free, >=50 occupied.
1. ray-cast the unknown cells each candidate goal would reveal (walls block the view);
2. greedily keep a few candidates that cover *different* unknown space (set cover);
3. order them so that much area is revealed early on a short route, and drive to the first.
"""
import itertools
import math

import numpy as np


def visible_unknown(grid, cell, range_cells, n_rays=180):
    """Flat indices of unknown cells visible from cell=(row, col)."""
    h, w = grid.shape
    angles = np.linspace(0.0, 2.0 * math.pi, n_rays, endpoint=False)
    radii = np.arange(1, int(range_cells) + 1)
    rows = np.rint(cell[0] + np.outer(np.sin(angles), radii)).astype(int)
    cols = np.rint(cell[1] + np.outer(np.cos(angles), radii)).astype(int)
    inside = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
    values = np.full(rows.shape, 100, dtype=np.int16)          # off the map blocks the ray
    values[inside] = grid[rows[inside], cols[inside]]
    clear = ~np.logical_or.accumulate(values >= 50, axis=1)    # up to, not including, the first wall
    hit = clear & (values < 0)
    return np.unique(rows[hit] * w + cols[hit])


def greedy_cover(views, distances, limit=6, min_new=1, d0=1.0):
    """Indices of up to `limit` views, each chosen for the most not-yet-covered cells per metre."""
    covered = np.empty(0, dtype=int)
    chosen = []
    new_counts = []
    while len(chosen) < limit:
        best, best_value, best_new = None, 0.0, None
        for i, view in enumerate(views):
            if i in chosen:
                continue
            new = np.setdiff1d(view, covered, assume_unique=True)
            value = len(new) / (distances[i] + d0)
            if len(new) >= min_new and value > best_value:
                best, best_value, best_new = i, value, new
        if best is None:
            break
        chosen.append(best)
        new_counts.append(len(best_new))
        covered = np.union1d(covered, best_new)
    return chosen, new_counts


def best_first(chosen, new_counts, distances, points, decay=0.15):
    """First stop of the order that maximises sum(new area * exp(-decay * metres driven until it)).

    distances[i]: path length from the robot; points[i]: (x, y), used for hops between stops.
    """
    if not chosen:
        return None
    best, best_value = chosen[0], -1.0
    for order in itertools.permutations(range(len(chosen))):
        travelled, value, previous = 0.0, 0.0, None
        for k in order:
            i = chosen[k]
            travelled += distances[i] if previous is None else math.dist(points[previous], points[i])
            value += new_counts[k] * math.exp(-decay * travelled)
            previous = i
        if value > best_value:
            best, best_value = chosen[order[0]], value
    return best


def pick(grid, cells, distances, points, range_cells, min_new=1, limit=6):
    """(index of the goal to drive to or None, list of visible-unknown arrays per candidate)."""
    views = [visible_unknown(grid, c, range_cells) for c in cells]
    chosen, new_counts = greedy_cover(views, distances, limit=limit, min_new=min_new)
    return best_first(chosen, new_counts, distances, points), views
