"""movingai_to_map: grid parsing, box merging, PGM/YAML/world output."""
import os
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
pytest.importorskip('PIL')
import movingai_to_map as mm  # noqa: E402

MAP = "type octile\nheight 3\nwidth 5\nmap\n@@...\n.T.O.\n.....\n"


def test_read_map(tmp_path):
    p = tmp_path / 'a.map'
    p.write_text(MAP)
    g = mm.read_map(str(p))
    assert g.shape == (3, 5)
    assert g[0].tolist() == [True, True, False, False, False]
    assert g[1].tolist() == [False, True, False, True, False]
    assert not g[2].any()


def test_read_map_pads_short_rows_and_truncates(tmp_path):
    p = tmp_path / 'a.map'
    p.write_text("height 2\nwidth 4\nmap\n@\n@@@@@@\n")
    g = mm.read_map(str(p))
    assert g.shape == (2, 4)
    assert g[0].tolist() == [True, False, False, False]
    assert g[1].all()


def test_boxes_merge_runs_and_stack():
    g = np.zeros((4, 5), bool)
    g[0:3, 1:3] = True    # 2-wide, 3-tall block
    g[3, 4] = True
    b = sorted(mm.boxes(g))
    assert b == [(1, 3, 0, 3), (4, 5, 3, 4)]


def test_boxes_nonadjacent_same_run_split():
    g = np.zeros((4, 3), bool)
    g[0, :] = True
    g[2, :] = True
    assert sorted(mm.boxes(g)) == [(0, 3, 0, 1), (0, 3, 2, 3)]


def test_boxes_cover_exactly_the_obstacles():
    rng = np.random.default_rng(1)
    g = rng.random((12, 15)) < 0.4
    rec = np.zeros_like(g)
    for x0, x1, y0, y1 in mm.boxes(g):
        assert not rec[y0:y1, x0:x1].any()
        rec[y0:y1, x0:x1] = True
    assert (rec == g).all()


def test_write_pgm_yaml(tmp_path):
    from PIL import Image
    g = np.array([[True, False], [False, False]])
    n = mm.write(g, 'm', str(tmp_path / 'o'), 0.5, False)
    assert n == 0
    im = np.asarray(Image.open(tmp_path / 'o' / 'm.pgm'))
    assert im.tolist() == [[0, 254], [254, 254]]
    meta = yaml.safe_load((tmp_path / 'o' / 'm.yaml').read_text())
    assert meta['resolution'] == 0.5 and meta['image'] == 'm.pgm'


def test_write_world_uses_template_and_box_positions(tmp_path):
    base = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'empty_room.world')
    if not os.path.exists(base):
        pytest.skip('empty_room.world missing')
    g = np.zeros((4, 4), bool)
    g[0, 0:2] = True
    n = mm.write(g, 'w1', str(tmp_path), 1.0, True)
    assert n == 1
    txt = (tmp_path / 'w1.world').read_text()
    assert "world name='w1'" in txt
    # box x 0..2 -> cx 1.0 ; row 0 of 4 -> cy = 4 - 0.5 = 3.5
    assert '<pose>1.000 3.500 1 0 0 0</pose>' in txt
    assert '<size>2.000 1.000 2</size>' in txt
    assert txt.rstrip().endswith('</sdf>')
