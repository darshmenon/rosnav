import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from visual_nav_gui import MapView, click_to_image_px, fit_image  # noqa: E402


def _grid():
    d = np.full((100, 100), -1, np.int16)
    d[20:80, 20:80] = 0
    return dict(data=d, res=0.1, ox=-5.0, oy=-5.0)


def test_world_pixel_round_trip():
    v = MapView(480, 480)
    v.fit(_grid())
    for x, y in ((0.0, 0.0), (1.5, -2.0), (-2.5, 2.5)):
        px, py = v.to_px(x, y)
        wx, wy = v.to_world(px, py)
        assert abs(wx - x) < 1 / v.scale + 1e-9 and abs(wy - y) < 1 / v.scale + 1e-9


def test_fit_keeps_known_area_in_view_and_y_is_up():
    v = MapView(480, 480)
    g = _grid()
    v.fit(g)
    assert 0 <= v.to_px(-2.9, -2.9)[0] < 480 and 0 <= v.to_px(2.9, 2.9)[1] < 480
    assert v.to_px(0, 2)[1] < v.to_px(0, -2)[1]


def test_render_draws_robot_goal_and_track_colours():
    v = MapView(200, 200)
    g = _grid()
    v.fit(g)
    t = np.full((100, 100), -1, np.int16)
    t[40:60, 40:60] = 100
    base = v.render(g)
    img = v.render(g, dict(data=t, res=0.1, ox=-5.0, oy=-5.0), pose=(0, 0, 0), goal=(2, 2))
    assert img.shape == (200, 200, 3) and (img != base).any()
    gx, gy = v.to_px(2, 2)
    assert tuple(img[gy - 9, gx]) != tuple(base[gy - 9, gx])     # goal ring drawn


def test_letterbox_click_maps_back_and_rejects_border():
    img = np.zeros((480, 640, 3), np.uint8)
    pic, s, ox, oy = fit_image(img, 640, 640)
    assert pic.shape == (640, 640, 3) and s == 1.0 and oy == 80
    assert click_to_image_px(100, 80 + 240, s, ox, oy, 640, 480) == (100.0, 240.0)
    assert click_to_image_px(100, 10, s, ox, oy, 640, 480) is None
