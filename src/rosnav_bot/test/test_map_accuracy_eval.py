import os, sys
import numpy as np, pytest, yaml
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
import map_accuracy_eval as m

WORLD = """<sdf version="1.6"><world name="w">
<model name="ground"><link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal></plane></geometry></collision></link></model>
<model name="b"><pose>1 1 0 0 0 0</pose><link name="l"><pose>0 0 0.5 0 0 0</pose>
 <collision name="c"><geometry><box><size>1 1 1</size></box></geometry></collision></link></model>
<model name="cyl"><link name="l"><pose>-1 -1 0.5 0 0 0</pose>
 <collision name="c"><geometry><cylinder><radius>0.5</radius><length>1</length></cylinder></geometry></collision></link></model>
<model name="low"><link name="l"><pose>2 -2 0.01 0 0 0</pose>
 <collision name="c"><geometry><box><size>1 1 0.02</size></box></geometry></collision></link></model>
<model name="hm"><link name="l"><collision name="c"><geometry><heightmap><uri>x</uri></heightmap></geometry></collision></link></model>
</world></sdf>"""


def make(tmp_path, gt_to_map):
    (tmp_path / "w.world").write_text(WORLD)
    shapes, _ = m.collect_shapes(m.ET.parse(str(tmp_path / "w.world")).getroot())
    gt = m.rasterise(shapes, (80, 80), 0.05, (-2.0, -2.0))
    img = np.full((80, 80), 254, np.uint8)  # free
    img[gt_to_map(gt)] = 0                  # occupied
    Image.fromarray(img).save(tmp_path / "m.pgm")
    yaml.safe_dump(dict(image="m.pgm", resolution=0.05, origin=[-2.0, -2.0, 0], negate=0,
                        occupied_thresh=0.65, free_thresh=0.25), open(tmp_path / "m.yaml", "w"))
    return str(tmp_path / "w.world"), str(tmp_path / "m.yaml"), gt


def test_shapes_filtered(tmp_path):
    w, _, gt = make(tmp_path, lambda g: g)
    rep, _, _ = m.evaluate(w, str(tmp_path / "m.yaml"))
    assert rep["shapes"] == 2 and rep["unsupported_geometry"] == ["heightmap"]
    assert abs(gt.sum() * 0.05**2 - (1.0 + np.pi * 0.25)) < 0.15


def test_perfect_map(tmp_path):
    w, y, _ = make(tmp_path, lambda g: g)
    rep, _, _ = m.evaluate(w, y)
    assert rep["occupied_iou"] == 1.0 and rep["false_occupied_cells"] == 0 and rep["unknown_fraction"] == 0


def test_shifted_map_tolerance(tmp_path):
    w, y, _ = make(tmp_path, lambda g: np.roll(g, 1, axis=1))
    rep, _, _ = m.evaluate(w, y)
    assert rep["occupied_iou"] < 1.0 and rep["false_occupied_cells"] > 0
    assert rep["tolerance_precision"] == 1.0


def test_missed_and_false(tmp_path):
    w, y, gt = make(tmp_path, lambda g: np.zeros_like(g))
    rep, _, _ = m.evaluate(w, y)
    assert rep["occupied_recall"] == 0 and rep["missed_obstacle_cells"] == gt.sum()


def test_tilted_box_footprint():
    import xml.etree.ElementTree as ET
    root = ET.fromstring('<sdf><model name="r"><pose>0 0 0.3 0 -0.4 0</pose><link name="l"><collision name="c"><geometry>'
                         '<box><size>2 1 0.1</size></box></geometry></collision></link></model></sdf>')
    (kind, poly), = m.collect_shapes(root)[0]
    assert poly[:, 0].max() - poly[:, 0].min() == pytest.approx(2 * np.cos(0.4) + 0.1 * np.sin(0.4), abs=1e-3)


def test_multi_terrain_smoke(tmp_path):
    w, y = os.path.join(ROOT, "worlds/multi_terrain.world"), os.path.join(ROOT, "maps/map_multi_terrain.yaml")
    if not (os.path.exists(w) and os.path.exists(y)):
        pytest.skip("multi_terrain world/map missing")
    rep, _, _ = m.evaluate(w, y)
    assert rep["shapes"] > 0 and 0.0 <= rep["unknown_fraction"] <= 1.0


def test_nav2_unknown_grey_is_not_scored_as_free(tmp_path):
    import numpy as np
    from PIL import Image
    img = np.full((20, 20), 205, np.uint8)  # all unknown, as Nav2 map_saver writes it
    Image.fromarray(img).save(tmp_path / "m.pgm")
    (tmp_path / "m.yaml").write_text("image: m.pgm\nmode: trinary\nresolution: 0.1\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    occ, free, _, _ = m.load_map(str(tmp_path / "m.yaml"))
    assert not occ.any() and not free.any()


def test_shapes_to_start_frame_moves_a_yawed_spawn(tmp_path):
    # robot at (1, 0) facing +y (yaw +90 deg): a box at world (1, 1) is 1 m straight ahead -> (1, 0) in the start frame;
    # a cylinder at world (-1, -1) maps to (-1, 2) (computed by hand)
    (tmp_path / "w.world").write_text(WORLD)
    shapes, _ = m.collect_shapes(m.ET.parse(str(tmp_path / "w.world")).getroot())
    moved = m.shapes_to_start_frame(shapes, (1.0, 0.0, np.pi / 2))
    poly = next(s for s in moved if s[0] == "poly")
    disc = next(s for s in moved if s[0] == "disc")
    assert np.allclose(poly[1].mean(0), (1.0, 0.0), atol=1e-6)
    assert np.allclose(disc[1:3], (-1.0, 2.0), atol=1e-6)
    assert disc[3] == 0.5


def test_spawn_option_fixes_a_start_frame_map(tmp_path):
    (tmp_path / "w.world").write_text(WORLD)
    shapes, _ = m.collect_shapes(m.ET.parse(str(tmp_path / "w.world")).getroot())
    spawn = (1.0, 0.0, np.pi / 2)
    gt = m.rasterise(m.shapes_to_start_frame(shapes, spawn), (120, 120), 0.05, (-3.0, -3.0))
    img = np.full((120, 120), 254, np.uint8)
    img[gt] = 0
    Image.fromarray(img).save(tmp_path / "m.pgm")
    yaml.safe_dump(dict(image="m.pgm", resolution=0.05, origin=[-3.0, -3.0, 0], negate=0,
                        occupied_thresh=0.65, free_thresh=0.25), open(tmp_path / "m.yaml", "w"))
    with_spawn, _, _ = m.evaluate(str(tmp_path / "w.world"), str(tmp_path / "m.yaml"), spawn)
    no_spawn, _, _ = m.evaluate(str(tmp_path / "w.world"), str(tmp_path / "m.yaml"))
    assert with_spawn["occupied_iou"] > 0.95
    assert no_spawn["occupied_iou"] < 0.5

