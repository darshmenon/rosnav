#!/usr/bin/env python3
"""Which costmap layer made a cell lethal or high? Pure numpy core + CLI (no ROS).

Merge rule = Nav2 Costmap2D master "updateWithMax": a layer cell of 255 (NO_INFORMATION) is skipped,
a master of 255 takes the layer value, otherwise master = max(master, layer). Lethal is 254.
A layer "causes" a cell when its value equals the merged value (ties: all tied layers are contributors;
a layer is the sole cause when it is the only one at that value).

CLI input: .npz (one 2D uint8 array per layer name) or .json {"layer": [[row...], ...]}.
  costmap_layer_attribution.py layers.npz --cell 12 7
  costmap_layer_attribution.py layers.npz --summary --high 200
"""
import argparse
import json
import logging
import sys

import numpy as np

LETHAL = 254
UNKNOWN = 255
log = logging.getLogger('costmap_layer_attribution')


def _stack(layers):
    if not layers:
        raise ValueError('need at least one layer')
    names = list(layers)
    arrs = [np.asarray(layers[n], dtype=np.int32) for n in names]
    shape = arrs[0].shape
    for n, a in zip(names, arrs):
        if a.ndim != 2 or a.shape != shape:
            raise ValueError(f'layer {n!r} shape {a.shape} != {shape} (all layers must be 2D, same shape)')
    log.debug('stacked %d layers %s shape=%s', len(names), names, shape)
    return names, np.stack(arrs)


def merge_max(layers):
    """Master grid after Nav2 max-merge (255 only where every layer is unknown)."""
    names, st = _stack(layers)
    known = np.where(st == UNKNOWN, -1, st)
    m = known.max(axis=0)
    return np.where(m < 0, UNKNOWN, m).astype(np.int32)


def cell_attribution(layers, x, y, high=None):
    """Explain one cell (x=column, y=row). Returns dict with master value, contributors, sole cause."""
    names, st = _stack(layers)
    h, w = st.shape[1:]
    if not (0 <= x < w and 0 <= y < h):
        raise IndexError(f'cell ({x},{y}) outside {w}x{h}')
    vals = {n: int(st[i, y, x]) for i, n in enumerate(names)}
    master = int(merge_max(layers)[y, x])
    contrib = [n for n, v in vals.items() if v == master and v != UNKNOWN] if master != UNKNOWN else []
    thr = LETHAL if high is None else high
    out = {'x': x, 'y': y, 'master': master, 'layer_values': vals, 'contributors': contrib,
           'sole_cause': contrib[0] if len(contrib) == 1 else None,
           'lethal': master == LETHAL, 'high': master != UNKNOWN and master >= thr}
    log.info('cell (%d,%d) master=%d contributors=%s', x, y, master, contrib)
    return out


def lethal_share(layers, high=None):
    """Per-layer share of lethal (or >= high) cells. Ties credit each tied layer (share_any) and
    the sole layer (share_sole); shares are fractions of the lethal/high cell count."""
    names, st = _stack(layers)
    master = merge_max(layers)
    thr = LETHAL if high is None else high
    mask = (master != UNKNOWN) & (master >= thr)
    total = int(mask.sum())
    res = {'threshold': thr, 'cells': total, 'layers': {}}
    n_at = np.zeros(master.shape, dtype=np.int32)
    hit = {}
    for i, n in enumerate(names):
        hit[n] = mask & (st[i] == master)
        n_at += hit[n]
    for n in names:
        any_ = int(hit[n].sum())
        sole = int((hit[n] & (n_at == 1)).sum())
        res['layers'][n] = {'any': any_, 'sole': sole,
                            'share_any': any_ / total if total else 0.0,
                            'share_sole': sole / total if total else 0.0}
    log.info('threshold %d: %d cells; %s', thr, total,
             {n: round(v['share_any'], 3) for n, v in res['layers'].items()})
    return res


def load_layers(path):
    if path.endswith('.npz'):
        z = np.load(path)
        return {k: z[k] for k in z.files}
    with open(path) as f:
        return {k: np.asarray(v) for k, v in json.load(f).items()}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('layers', help='.npz or .json of per-layer 2D cost grids')
    ap.add_argument('--cell', nargs=2, type=int, metavar=('X', 'Y'))
    ap.add_argument('--summary', action='store_true')
    ap.add_argument('--high', type=int, default=None, help='count cells >= this instead of lethal only')
    ap.add_argument('-v', '--verbose', action='store_true')
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO, format='%(levelname)s %(message)s')
    try:
        layers = load_layers(a.layers)
    except (OSError, ValueError, KeyError) as e:
        log.error('cannot load %s: %s', a.layers, e)
        return 2
    out = {}
    try:
        if a.cell:
            out['cell'] = cell_attribution(layers, a.cell[0], a.cell[1], a.high)
        if a.summary or not a.cell:
            out['share'] = lethal_share(layers, a.high)
    except (ValueError, IndexError) as e:
        log.error('%s', e)
        return 2
    print(json.dumps(out, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
