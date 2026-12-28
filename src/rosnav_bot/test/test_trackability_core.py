import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from trackability_core import TrackabilityGrid, frame_score  # noqa: E402


def test_frame_score_ordering():
    assert frame_score('OK') == 1.0 and frame_score('LOST') == 0.0
    assert frame_score('INIT') is None
    assert frame_score('WEAK', 20) < frame_score('WEAK', 140) < 1.0


def test_paints_only_the_wedge_ahead():
    g = TrackabilityGrid(size_m=20, resolution=0.25)
    assert g.update(0, 0, 0.0, 0.0) > 0
    assert g.risk(2.0, 0.0) == 1.0          # ahead: tracking lost
    assert math.isnan(g.value(-2.0, 0.0))   # behind: never seen
    assert math.isnan(g.value(0.0, 2.5))    # far to the side, outside the 90 deg wedge


def test_ema_blends_and_unknown_is_no_evidence():
    g = TrackabilityGrid(size_m=20, resolution=0.25, alpha=0.5)
    g.update(0, 0, 0.0, 0.0)
    g.update(0, 0, 0.0, 1.0)
    assert abs(g.value(2.0, 0.0) - 0.5) < 1e-6
    assert g.risk(-3.0, 0.0) == 0.0
    assert g.update(0, 0, 0.0, None) == 0


def test_slows_down_before_a_lost_patch_and_prefers_the_good_route():
    g = TrackabilityGrid(size_m=30, resolution=0.25)
    for x in (4.0, 4.5, 5.0, 5.5):          # patch on the +x axis where tracking was lost
        g.update(x - 1.0, 0.0, 0.0, 0.0)
        g.update(x - 1.0, 5.0, 0.0, 1.0)    # a well-tracked corridor 5 m to the left
    assert g.speed_scale(3.0, 0.0, 0.0) < 0.6
    assert g.speed_scale(3.0, 5.0, 0.0) > 0.99
    bad, good = [(0, 0), (8, 0)], [(0, 5), (8, 5)]
    assert g.path_risk(bad) > g.path_risk(good) + 0.3


def test_occupancy_values():
    g = TrackabilityGrid(size_m=10, resolution=0.5)
    g.update(0, 0, 0.0, 0.25)
    occ = g.to_occupancy()
    assert occ.min() == -1 and occ.max() == 75


def test_occupancy_risk_ignores_unseen_cells():
    import numpy as np
    from trackability_core import occupancy_risk
    d = np.full((20, 20), -1, np.int8)
    assert occupancy_risk(d, 0.5, 0.0, 0.0, 5.0, 5.0) == 0.0
    d[9:12, 9:12] = 100
    assert occupancy_risk(d, 0.5, 0.0, 0.0, 5.0, 5.0) == 1.0


def test_snap_to_free_moves_off_a_wall_and_gives_up_when_boxed_in():
    import numpy as np
    from trackability_core import snap_to_free
    d = np.zeros((40, 40), np.int16)
    d[:, 20:23] = 100                                   # wall at x = 10..11.5 m (res 0.5)
    x, y = snap_to_free(d, 0.5, 0.0, 0.0, 10.5, 10.0, max_dist=3.0)
    assert d[int(y / 0.5), int(x / 0.5)] == 0 and abs(x - 10.5) <= 3.0
    assert snap_to_free(np.full((40, 40), 100, np.int16), 0.5, 0.0, 0.0, 10.0, 10.0) is None


def test_track_summary_counts_events_and_runs():
    from trackability_core import track_summary
    q = [1, 1, 0, 0, 0, 1, 0.5, 0, 1, 1]
    r = track_summary(q, times=[float(i) for i in range(10)])
    assert r['samples'] == 10 and r['lost_events'] == 2 and r['longest_lost'] == 2.0
    assert r['tracked_pct'] == 50.0 and r['lost_pct'] == 40.0
    assert track_summary([]) is None


def test_heading_bins_blank_from_one_side_only():
    import math
    from trackability_core import TrackabilityGrid
    g = TrackabilityGrid(size_m=20.0, resolution=0.25, alpha=1.0, heading_bins=8)
    for _ in range(3):
        g.update(0.0, 0.0, 0.0, 0.0)            # looking +x from the origin: tracking lost
        g.update(3.0, 0.0, math.pi, 1.0)        # looking -x from (3, 0) at the same wedge: fine
    assert g.risk(1.5, 0.0, yaw=0.0) > 0.9      # blind when approached facing +x
    assert g.risk(1.5, 0.0, yaw=math.pi) < 0.1  # fine when approached facing -x
    assert g.speed_scale(0.0, 0.0, 0.0) < 0.5   # slows before entering from the blind side
    assert g.speed_scale(2.0, 0.0, math.pi) > 0.9


def test_heading_bins_default_is_unchanged_and_unseen_heading_falls_back():
    import math
    from trackability_core import TrackabilityGrid
    a = TrackabilityGrid(size_m=20.0, resolution=0.25, alpha=1.0)
    b = TrackabilityGrid(size_m=20.0, resolution=0.25, alpha=1.0, heading_bins=8)
    for g in (a, b):
        g.update(0.0, 0.0, 0.0, 0.0)
    assert a.bscore is None
    assert (a.score[~np.isnan(a.score)] == b.score[~np.isnan(b.score)]).all()
    assert abs(b.risk(1.5, 0.0, yaw=math.pi / 2) - b.risk(1.5, 0.0)) < 1e-6   # never seen from that side: aggregate


def test_wall_blocks_the_wedge_and_off_grid_risk_is_zero():
    import numpy as np
    from trackability_core import TrackabilityGrid, occupancy_risk
    g = TrackabilityGrid(size_m=20, resolution=0.25)
    occ = np.zeros((80, 80), np.int16)
    occ[:, 50:52] = 100                                # wall at x = 2.5..3.0 m (origin -10)... in map coords below
    occupancy = (occ, 0.25, -10.0, -10.0)              # wall column 50 -> x = 2.5 m
    g.update(0, 0, 0.0, 0.0, reach=3.0, occupancy=occupancy)
    assert g.risk(2.0, 0.0) == 1.0                    # before the wall: painted
    assert g.risk(2.9, 0.0) == 0.0                    # behind it: untouched
    d = np.full((20, 20), 100, np.int8)
    assert occupancy_risk(d, 0.5, 0.0, 0.0, -90.0, 5.0) == 0.0
    assert occupancy_risk(d, 0.5, 0.0, 0.0, 5.0, 5.0) == 1.0


def test_track_penalty_uses_risk_and_defaults_off():
    import types
    import numpy as np
    import frontier_coordinator as fc
    o = object.__new__(fc.FrontierCoordinator)
    assert o._track_penalty({'point': (1.0, 1.0)}) == 0.0          # attributes missing: off
    o._track_w, o._track = 2.0, types.SimpleNamespace(
        data=[100] * 16, info=types.SimpleNamespace(
            height=4, width=4, resolution=0.5, origin=types.SimpleNamespace(position=types.SimpleNamespace(x=0.0, y=0.0))))
    assert abs(o._track_penalty({'point': (1.0, 1.0)}) - 2.0) < 1e-9
    o._track_w = 0.0
    assert o._track_penalty({'point': (1.0, 1.0)}) == 0.0
