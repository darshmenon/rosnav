"""Structure checks for the opt-in velocity_polygon collision monitor YAML (offline; never run in Nav2)."""
import ast
import math
import os

import yaml

CFG = os.path.join(os.path.dirname(__file__), '..', 'config')
KEYS = ('points', 'linear_min', 'linear_max', 'theta_min', 'theta_max')


def _load(name):
    with open(os.path.join(CFG, name)) as f:
        return yaml.safe_load(f)


def _limits():
    p = _load('nav2_params_jazzy.yaml')['velocity_smoother']['ros__parameters']
    return (p['min_velocity'][0], p['max_velocity'][0], p['min_velocity'][2], p['max_velocity'][2])


def _polys():
    p = _load('nav2_collision_monitor_velocity.yaml')['collision_monitor']['ros__parameters']
    for name in p['polygons']:
        yield name, p[name]


def test_default_params_unchanged():
    p = _load('nav2_params_jazzy.yaml')['collision_monitor']['ros__parameters']
    assert p['polygons'] == ['FootprintApproach']


def test_structure_and_points():
    n = 0
    for name, poly in _polys():
        assert poly['type'] == 'velocity_polygon'
        assert poly['action_type'] in ('stop', 'slowdown')
        assert poly['holonomic'] is False
        subs = poly['velocity_polygons']
        assert len(subs) >= 2 and len(set(subs)) == len(subs)
        for s in subs:
            sp = poly[s]
            for k in KEYS:
                assert k in sp, f'{name}.{s} missing {k}'
            assert sp['linear_min'] < sp['linear_max'] and sp['theta_min'] < sp['theta_max']
            pts = ast.literal_eval(sp['points'])
            assert len(pts) >= 3
            assert all(len(q) == 2 and all(math.isfinite(v) for v in q) for q in pts)
            n += 1
    assert n >= 6


def test_ranges_tile_velocity_limits_without_overlap_or_gap():
    lmin, lmax, tmin, tmax = _limits()
    for name, poly in _polys():
        rects = []
        for s in poly['velocity_polygons']:
            sp = poly[s]
            rects.append((sp['linear_min'], sp['linear_max'], sp['theta_min'], sp['theta_max']))
        # positive-area overlap is forbidden (touching edges are fine)
        for i, a in enumerate(rects):
            for b in rects[i + 1:]:
                ow = min(a[1], b[1]) - max(a[0], b[0])
                oh = min(a[3], b[3]) - max(a[2], b[2])
                assert not (ow > 1e-9 and oh > 1e-9), f'{name}: overlap {a} {b}'
        # coverage: total area equals limit box and everything lies inside it
        assert all(r[0] >= lmin and r[1] <= lmax and r[2] >= tmin and r[3] <= tmax for r in rects)
        area = sum((r[1] - r[0]) * (r[3] - r[2]) for r in rects)
        assert abs(area - (lmax - lmin) * (tmax - tmin)) < 1e-6, f'{name}: gap or shortfall'
