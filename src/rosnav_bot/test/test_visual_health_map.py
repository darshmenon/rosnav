"""visual_health_map: frame score, learned grid, loss memory, SpeedFilter values, save/load."""
import importlib.util
import os

import numpy as np

_SCRIPT = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'visual_health_map.py')
_spec = importlib.util.spec_from_file_location('visual_health_map', _SCRIPT)
vh = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(vh)


def _textured():
    return np.random.default_rng(0).integers(0, 255, (120, 160)).astype(np.uint8)


def test_frame_health_blank_dark_textured():
    assert vh.frame_health(_textured()) > 0.9
    assert vh.frame_health(np.full((120, 160), 128, np.uint8)) < 0.1      # blank wall
    assert vh.frame_health((_textured() * 0.05).astype(np.uint8)) < 0.5    # very dark
    assert vh.frame_health(np.full((120, 160), 250, np.uint8)) < 0.1      # blown out


def test_unvisited_cells_stay_full_speed():
    g = vh.HealthGrid(size_m=10, resolution=0.5, origin=(-5, -5))
    assert not g.speed_mask().any()


def test_poor_frames_slow_the_cell_down():
    g = vh.HealthGrid(size_m=10, resolution=0.5, origin=(-5, -5))
    for _ in range(10):
        g.observe(1.0, 1.0, 0.0)
        g.observe(-2.0, -2.0, 1.0)
    m = g.speed_mask(min_speed=0.5)
    c_bad, c_good = g._cell(1.0, 1.0), g._cell(-2.0, -2.0)
    assert m[c_bad] == 50 and m[c_good] == 0                              # half speed vs full speed


def test_observed_loss_marks_cells_even_if_frames_look_fine():
    g = vh.HealthGrid(size_m=10, resolution=0.5, origin=(-5, -5), loss_radius=1.0, loss_step=0.5)
    g.observe(0.0, 0.0, 1.0)
    assert g.speed_mask()[g._cell(0.0, 0.0)] == 0
    n = g.mark_loss(0.0, 0.0)
    assert n > 1
    g.mark_loss(0.0, 0.0)                                                 # second loss at the same place
    assert g.speed_mask(min_speed=0.5)[g._cell(0.0, 0.0)] > 30
    assert g.speed_mask()[g._cell(3.0, 3.0)] == 0                         # far cell untouched


def test_loss_penalty_decays():
    g = vh.HealthGrid(size_m=10, resolution=0.5, origin=(-5, -5), loss_decay=0.5)
    g.mark_loss(0.0, 0.0)
    before = g.loss.max()
    for _ in range(5):
        g.decay()
    assert g.loss.max() < before / 10


def test_outside_grid_ignored():
    g = vh.HealthGrid(size_m=10, resolution=0.5, origin=(-5, -5))
    assert g.observe(99.0, 0.0, 0.0) is False and g.mark_loss(99.0, 0.0) == 0


def test_save_load_roundtrip_and_layout_guard(tmp_path):
    g = vh.HealthGrid(size_m=10, resolution=0.5, origin=(-5, -5))
    g.observe(1.0, 1.0, 0.2)
    g.mark_loss(2.0, 2.0)
    p = str(tmp_path / 's.npz')
    g.save(p)
    h = vh.HealthGrid(size_m=10, resolution=0.5, origin=(-5, -5))
    assert h.load(p) and (h.speed_mask() == g.speed_mask()).all()
    other = vh.HealthGrid(size_m=10, resolution=0.25, origin=(-5, -5))
    assert other.load(p) is False


def test_unseen_cells_near_a_loss_start_pessimistic():
    g = vh.HealthGrid(size_m=10, resolution=0.5, origin=(-5, -5), loss_radius=1.0)
    g.mark_loss(0.0, 0.0)
    assert g.health[g._cell(0.5, 0.0)] == 0.3 and g.speed_mask()[g._cell(0.5, 0.0)] > 0
