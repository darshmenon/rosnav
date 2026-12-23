import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import rosnav_report as rr


def run(moving_until, total=30.0, dt=0.1):
    t = [i * dt for i in range(int(total / dt))]
    poses = [(0.3 * min(x, moving_until), 0.0, 0.0) for x in t]
    return t, poses


def test_stall_found_only_while_commanded():
    t, poses = run(10.0)
    cmd = [(0.3, 0.0)] * len(t)
    stalls = rr.find_stalls(t, poses, t, cmd)
    assert len(stalls) == 1 and abs(stalls[0][0] - 10.0) < 0.5 and stalls[0][1] > 29.0
    assert rr.find_stalls(t, poses, t, [(0.0, 0.0)] * len(t)) == []
    assert rr.find_stalls(t, poses, [], []) == []
    assert rr.find_stalls(t, poses, [0.0], [(0.3, 0.0)]) == []       # one stale command


def test_turning_in_place_is_not_a_stall():
    t, _ = run(0.0)
    poses = [(0.0, 0.0, 0.5 * x) for x in t]
    assert rr.find_stalls(t, poses, t, [(0.0, 0.5)] * len(t)) == []


def test_drift_ignores_start_offset():
    t = [float(i) for i in range(11)]
    gt = [(5.0, 2.0 + i, np.pi / 2) for i in range(11)]      # world frame, heading +y
    odom = [(1.1 * i, 0.0, 0.0) for i in range(11)]          # odom frame, reads 10 % long
    d = rr.drift(t, odom, t, gt)
    assert abs(d['final_m'] - 1.0) < 1e-6 and abs(d['percent_of_path'] - 10.0) < 1e-6
    assert rr.drift([], [], t, gt) is None


def test_growth_plateau():
    g = rr.growth([0.0, 10.0, 20.0, 100.0], [10.0, 50.0, 99.0, 100.0])
    assert g['stopped_growing_s'] == 20.0 and g['flat_tail_s'] == 80.0
    assert rr.growth([], []) is None and rr.growth([0.0, 50.0], [9.0, 9.0]) is None


def test_grid_field_flips_rows():
    data = [-1] * 9
    data[0] = 100          # bottom-left cell of the message
    data[1] = 0
    f = rr.grid_field(3, 3, data, 1.0, (0.0, 0.0))
    assert f.dist[2, 0] == 0 and f.free[2, 1] and not f.free[0, 0]


def test_look_first_ranks_longest_stall_and_bad_window():
    buckets = [{'consistency_2': c, 't_bag': 100.0 + 10 * i} for i, c in enumerate((0.9, 0.4, 0.9, 0.9))]
    out = rr.look_first(100.0, [(105.0, 111.0), (120.0, 140.0)], buckets, None, 10.0)
    assert [t for t, _ in out] == [20.0, 5.0, 10.0]
    assert 'Nothing stood out.' in rr.markdown({'bag': 'b', 'duration_s': 1.0, 'look_first': []})
