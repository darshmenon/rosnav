"""dynamic_obstacle_predictor: shadow points and mask geometry, without spinning a node (fake publisher, no clock)."""
import os
import sys
import types

import pytest

pytest.importorskip('rclpy')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import dynamic_obstacle_predictor as dop  # noqa: E402


class _Clock:
    def now(self):
        return types.SimpleNamespace(to_msg=lambda: __import__('builtin_interfaces.msg', fromlist=['Time']).Time())


def make(tracks, **kw):
    n = object.__new__(dop.DynamicObstaclePredictor)
    p = dict(_map_frame='map', _resolution=0.1, _obstacle_radius=0.35, _horizon=1.5, _steps=3, _padding=0.5,
             _min_speed=0.05)
    p.update(kw)
    n.__dict__.update(p, _tracks=tracks)
    n.published = []
    n._pub = types.SimpleNamespace(publish=n.published.append)
    n.get_clock = lambda: _Clock()
    return n


def cell(g, x, y):
    col = int((x - g.info.origin.position.x) / g.info.resolution)
    row = int((y - g.info.origin.position.y) / g.info.resolution)
    return g.data[row * g.info.width + col]


def test_moving_track_gets_a_shadow_ahead_only():
    n = make([dict(x=1.0, y=2.0, vx=0.4, vy=0.0)])
    c = n._footprint_centers()
    assert c[0] == (1.0, 2.0) and len(c) == 4
    assert c[-1] == pytest.approx((1.6, 2.0))                 # 0.4 m/s * 1.5 s
    assert all(x >= 1.0 for x, _ in c)


def test_slow_track_has_no_shadow():
    assert make([dict(x=0, y=0, vx=0.02, vy=0.01)])._footprint_centers() == [(0, 0)]


def test_mask_marks_current_and_predicted_cells_and_leaves_far_cells_free():
    n = make([dict(x=1.0, y=2.0, vx=0.0, vy=-0.4)])
    n._publish_mask()
    g, = n.published
    assert g.header.frame_id == 'map' and g.info.resolution == pytest.approx(0.1)
    assert cell(g, 1.0, 2.0) == 100 and cell(g, 1.0, 1.4) == 100       # now and at +1.5 s
    assert cell(g, 1.0, 1.7) == 100                                     # between, from the middle shadow steps
    assert cell(g, 1.0, 2.0 + 0.6) == 0                                 # behind the obstacle is not marked
    assert len(g.data) == g.info.width * g.info.height


def test_mask_radius_is_respected():
    n = make([dict(x=0.0, y=0.0, vx=0.0, vy=0.0)])
    n._publish_mask()
    g, = n.published
    assert cell(g, 0.30, 0.0) == 100 and cell(g, 0.45, 0.0) == 0
    assert sum(v == 100 for v in g.data) == 49          # disc of ceil(0.35 / 0.1) = 4 cells radius


def test_no_tracks_publishes_all_free_placeholder():
    n = make([])
    n._publish_mask()
    g, = n.published
    assert (g.info.width, g.info.height, list(g.data)) == (1, 1, [0])


def test_state_message_parsing_ignores_garbage():
    n = make([dict(x=9, y=9, vx=0, vy=0)])
    n._on_state(types.SimpleNamespace(data='not json'))
    assert n._tracks == [dict(x=9, y=9, vx=0, vy=0)]                    # bad message keeps the last tracks
    n._on_state(types.SimpleNamespace(data='{"moving_obstacles": []}'))
    assert n._tracks == []
    n._on_state(types.SimpleNamespace(data='{}'))
    assert n._tracks == []
