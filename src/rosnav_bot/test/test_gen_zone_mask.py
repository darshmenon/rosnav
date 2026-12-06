"""Tight-gap detection used to build keep-out zones (scripts/gen_zone_mask.py)."""
import importlib.util
import os

_SCRIPT = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'gen_zone_mask.py')
_spec = importlib.util.spec_from_file_location('gen_zone_mask', _SCRIPT)
gen_zone_mask = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gen_zone_mask)


def test_narrow_gap_is_blocked_and_door_is_not():
    # (x0, x1, y0, y1): a 0.4 m slot between the first two, a 1.5 m door between the last two
    boxes = [(0.0, 1.0, 0.0, 2.0), (1.4, 2.0, 0.0, 2.0), (3.5, 4.0, 0.0, 2.0)]
    assert gen_zone_mask.tight_gaps(boxes, 0.96) == [(1.0, 0.0, 1.4, 2.0)]


def test_hospital_doorways_stay_open():
    world = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'hospital.world')
    zones = gen_zone_mask.tight_gaps(gen_zone_mask.world_boxes(world), 0.96)
    assert zones
    for door in ((-10.0, -2.0), (-4.0, 2.0), (2.0, -2.0), (2.0, 2.0), (9.0, -2.0)):
        assert not any(x0 < door[0] < x1 and y0 < door[1] < y1 for x0, y0, x1, y1 in zones)


def test_wide_hospital_has_wider_doorways():
    def door_widths(name):
        path = os.path.join(os.path.dirname(__file__), '..', 'worlds', name)
        boxes = gen_zone_mask.world_boxes(path)
        widths = []
        for y in (2.0, -2.0):
            row = sorted((x0, x1) for x0, x1, y0, y1 in boxes if abs((y0 + y1) / 2 - y) < 0.01 and y1 - y0 < 0.3)
            widths += [round(n[0] - p[1], 2) for p, n in zip(row, row[1:]) if n[0] - p[1] > 0.5]
        return widths

    assert door_widths('hospital.world') == [1.5] * 7
    assert door_widths('hospital_wide.world') == [1.8] * 7
