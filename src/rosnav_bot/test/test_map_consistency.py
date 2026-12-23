import math, os, sys
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import map_consistency as mc

RES, ORIGIN, HALF = 0.05, (-5.0, -5.0), 4.0


def room():
    """10x10 m map, square room with 2-cell thick walls at |x|,|y| = 4, free inside, unknown outside."""
    n = int(10 / RES)
    occ, free = np.zeros((n, n), bool), np.zeros((n, n), bool)
    lo, hi = int((-HALF + 5) / RES), int((HALF + 5) / RES)
    free[lo:hi, lo:hi] = True
    for a in (lo, hi - 2):
        occ[a:a + 2, lo:hi] = True
        occ[lo:hi, a:a + 2] = True
    free &= ~occ
    return mc.distance_field(occ, RES, free, ORIGIN)


def simulate(pose, n=360):
    """Ranges from `pose` to the room walls (analytic ray cast of the square |x|,|y| = HALF)."""
    x, y, yaw = pose
    ang = -math.pi + 2 * math.pi * np.arange(n) / n
    r = np.empty(n)
    for i, a in enumerate(ang):
        dx, dy = math.cos(a + yaw), math.sin(a + yaw)
        ts = []
        if abs(dx) > 1e-9:
            ts.append((math.copysign(HALF, dx) - x) / dx)
        if abs(dy) > 1e-9:
            ts.append((math.copysign(HALF, dy) - y) / dy)
        r[i] = min(t for t in ts if t > 0)
    return r, -math.pi, 2 * math.pi / n


def points_for(true_pose, used_pose):
    r, amin, ainc = simulate(true_pose)
    return mc.scan_to_points(r, amin, ainc, 0.1, 30.0, used_pose)


def test_scan_to_points_geometry_and_filtering():
    r = np.array([1.0, np.nan, np.inf, 0.01, 30.0, 2.0])
    p = mc.scan_to_points(r, 0.0, math.pi / 2, 0.1, 30.0, (1.0, 2.0, 0.0))
    # beam 0 along +x: (2,2); beam 5 at angle 5*pi/2 = +y: (1, 4); the rest dropped (nan, inf, <min, max range)
    assert p.shape == (2, 2)
    assert np.allclose(p[0], (2.0, 2.0)) and np.allclose(p[1], (1.0, 4.0))
    q = mc.scan_to_points(np.array([1.0]), 0.0, 0.1, 0.1, 30.0, (0, 0, math.pi / 2))
    assert np.allclose(q[0], (0.0, 1.0), atol=1e-9)


def test_perfect_pose_is_consistent():
    f = room()
    s = mc.score_points(points_for((0.5, -0.3, 0.4), (0.5, -0.3, 0.4)), f)
    assert s['n'] == 360 and s['consistency_1'] > 0.99 and s['consistency_2'] > 0.99
    assert s['median_m'] <= RES and s['contradiction'] < 0.01 and s['outside'] == 0


def test_pose_error_lowers_consistency():
    f = room()
    good = mc.score_points(points_for((0, 0, 0), (0, 0, 0)), f)
    bad = mc.score_points(points_for((0, 0, 0), (0.3, 0.0, 0.0)), f)
    assert bad['consistency_2'] < good['consistency_2'] - 0.3
    assert bad['median_m'] > 0.1 or bad['contradiction'] > 0.2


def test_beams_into_free_cells_are_contradictions():
    f = room()
    pts = np.array([[0.0, 0.0], [1.0, 1.0], [-2.0, 0.5], [4.0, 0.0]])  # three in the free interior, one on the wall
    s = mc.score_points(pts, f)
    assert s['contradiction'] == 0.75 and s['consistency_2'] == 0.25 and s['p95_m'] > 1.0


def test_outside_points_are_misses_and_empty_is_none():
    f = room()
    s = mc.score_points(np.array([[100.0, 100.0], [4.0, 0.0]]), f)
    assert s['outside'] == 0.5 and s['consistency_2'] == 0.5
    e = mc.score_points(np.zeros((0, 2)), f)
    assert e['n'] == 0 and e['consistency_2'] is None


def test_bucket_scores_show_drift():
    f = room()
    items = []
    for i in range(30):                      # 30 s at 1 Hz; pose error grows 0 -> 0.5 m
        err = 0.5 * i / 29
        items.append((100.0 + i, points_for((0, 0, 0), (err, 0, 0))))
    b = mc.bucket_scores(items, f, 10.0)
    assert [x['t0'] for x in b] == [0.0, 10.0, 20.0]
    assert b[0]['consistency_2'] > b[1]['consistency_2'] > b[2]['consistency_2']
    assert b[0]['n'] == 10 * 360


def test_tf2d_chain():
    tf = mc.Tf2D()
    tf.add('map', 'odom', 0.0, (1.0, 0.0, math.pi / 2))
    tf.add('odom', 'base_link', 5.0, (1.0, 0.0, 0.0))
    tf.add('base_link', 'laser', -1e18, (0.2, 0.0, 0.0))
    tf.finish()
    x, y, yaw = tf.chain('laser', 'map', 6.0)
    assert np.allclose((x, y, yaw), (1.0, 1.2, math.pi / 2))
    assert tf.chain('laser', 'nowhere', 6.0) is None


def test_tf_age_limit_and_no_future_samples():
    tf = mc.Tf2D(max_age=1.0)
    tf.add('map', 'odom', 10.0, (1.0, 0.0, 0.0))
    tf.add('odom', 'laser', mc.STATIC, (0.0, 0.0, 0.0))
    tf.finish()
    assert tf.chain('laser', 'map', 10.5) is not None     # fresh, static edge never expires
    assert tf.chain('laser', 'map', 9.5) is not None      # small start-up offset
    assert tf.chain('laser', 'map', 5.0) is None          # long before the first sample
    assert tf.chain('laser', 'map', 12.0) is None         # stale


def _wall_map(cols, n=100, rows=slice(20, 80)):
    m = np.zeros((n, n), bool)
    m[rows, cols[0]:cols[1]] = True
    return m


def test_msd_mad_identical_maps_are_zero():
    ref = _wall_map((60, 62))
    r = mc.msd_mad(ref, ref, 0.1, (0.0, 0.0), (0.0, 5.0))
    assert r['msd_m'] == 0.0 and r['mad_m'] == 0.0 and r['n'] == int(ref.sum())


def test_msd_sign_follows_the_sensor_side():
    # wall 1 cell thick at col 60; sensor to the left (x = 0), grid origin 0, res 0.1
    ref = _wall_map((60, 61))
    away = _wall_map((63, 64))          # 3 cells farther from the sensor: +0.3 m
    toward = _wall_map((57, 58))        # 3 cells nearer: -0.3 m
    a = mc.msd_mad(away, ref, 0.1, (0.0, 0.0), (0.0, 5.0))
    t = mc.msd_mad(toward, ref, 0.1, (0.0, 0.0), (0.0, 5.0))
    assert abs(a['msd_m'] - 0.3) < 1e-9 and abs(t['msd_m'] + 0.3) < 1e-9
    assert a['mad_m'] < 1e-9 and t['mad_m'] < 1e-9        # a pure shift is not thickening


def test_mad_sees_thickening_but_msd_cancels():
    ref = _wall_map((60, 61))
    thick = _wall_map((57, 64))         # 3 cells each side of the reference wall (cols 57-63): symmetric
    r = mc.msd_mad(thick, ref, 0.1, (0.0, 0.0), (0.0, 5.0))
    assert abs(r['msd_m']) < 1e-9
    assert abs(r['mad_m'] - (0.3 + 0.2 + 0.1 + 0 + 0.1 + 0.2 + 0.3) / 7) < 1e-9


def test_msd_mad_shift_plus_thickening_separates():
    ref = _wall_map((60, 61))
    both = _wall_map((62, 67))          # cols 62-66: distances 2..6 cells outward
    r = mc.msd_mad(both, ref, 0.1, (0.0, 0.0), (0.0, 5.0))
    assert abs(r['msd_m'] - 0.4) < 1e-9 and abs(r['mad_m'] - 0.12) < 1e-9


def test_msd_mad_empty_inputs():
    z = np.zeros((10, 10), bool)
    assert mc.msd_mad(z, z, 0.1)['msd_m'] is None
    assert mc.msd_mad(_wall_map((3, 4), 10, slice(0, 10)), z, 0.1)['mad_m'] is None


def grid_room(grow=0):
    """room() whose walls are `grow` cells thicker toward the inside."""
    f = room()
    occ = f.dist == 0
    lo, hi = int((-HALF + 5) / RES), int((HALF + 5) / RES)
    for k in range(grow):
        a, b = lo + 2 + k, hi - 3 - k
        occ[a, lo:hi] = occ[b, lo:hi] = True
        occ[lo:hi, a] = occ[lo:hi, b] = True
    return mc.distance_field(occ, RES, ~occ, ORIGIN)


def walls_for(field, true_pose=(0.3, -0.2, 0.1), used_pose=None, noise=0.0):
    used_pose = used_pose or true_pose
    r, amin, ainc = simulate(true_pose, 1440)
    r = r + noise * np.random.default_rng(0).standard_normal(r.size)
    pts = mc.scan_to_points(r, amin, ainc, 0.1, 30.0, used_pose)
    return mc.wall_errors(mc.wall_residuals(used_pose[:2], pts, field))


# The room's faces are on cell boundaries (|x|,|y| = 3.9 inner), the simulated walls at 4.0: scans land 2 cells deep.
BASE = -0.1


def test_wall_errors_perfect_pose():
    w = walls_for(grid_room())
    assert abs(w['shift_x_m']) < 0.01 and abs(w['shift_y_m']) < 0.01
    assert abs(w['inflation_m'] + BASE) < 0.02 and w['spread_m'] < 0.02
    assert abs(w['thickness_m'] - 0.1) < 0.02


def test_wall_shift_is_recovered():
    w = walls_for(grid_room(), (0.3, -0.2, 0.1), (0.38, -0.25, 0.1))
    assert abs(w['shift_x_m'] - 0.08) < 0.015 and abs(w['shift_y_m'] + 0.05) < 0.015
    assert abs(w['inflation_m'] + BASE) < 0.02


def test_thickened_walls_show_inflation_and_thickness():
    thin, thick = walls_for(grid_room()), walls_for(grid_room(grow=2))
    assert abs(thick['inflation_m'] - thin['inflation_m'] - 0.1) < 0.02
    assert abs(thick['thickness_m'] - 0.2) < 0.02
    assert abs(thick['shift_x_m']) < 0.01


def test_range_noise_shows_as_spread():
    w = walls_for(grid_room(), noise=0.04)
    assert 0.025 < w['spread_m'] < 0.055


def test_wall_shift_unknown_with_one_wall_direction():
    q, n, t = np.full(100, 0.02), np.tile((1.0, 0.0), (100, 1)), np.full(100, 0.05)
    w = mc.wall_errors((q, n, t))
    assert w['shift_x_m'] is None and w['inflation_m'] is None and w['thickness_m'] == 0.05
    assert mc.wall_errors(mc.wall_residuals((0, 0), np.zeros((0, 2)), room()))['wall_beams'] == 0
