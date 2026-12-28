"""gen_terrain_speed_mask: SDF zone parsing and mask rasterisation via the CLI on a synthetic world."""
import os
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
pytest.importorskip('PIL')
from PIL import Image  # noqa: E402
import gen_terrain_speed_mask as g  # noqa: E402

WORLD = """<sdf><world>
<model name="terrain_ice"><pose>2 2 0 0 0 0</pose><link><collision><geometry><box><size>2 2 0.1</size></box></geometry>
<surface><friction><ode><mu>0.25</mu></ode></friction></surface></collision></link></model>
<model name="terrain_grip"><pose>-2 -2 0 0 0 0</pose><link><collision><geometry><box><size>2 2 0.1</size></box></geometry>
<surface><friction><ode><mu>1.2</mu></ode></friction></surface></collision></link></model>
<model name="terrain_broken"><pose>0 0 0 0 0 0</pose></model>
<model name="other"><pose>9 9 0 0 0 0</pose></model>
</world></sdf>"""


def test_parse_zones(tmp_path):
    w = tmp_path / 'w.world'
    w.write_text(WORLD)
    z = g.parse_terrain_zones(str(w))
    assert [x['name'] for x in z] == ['terrain_ice', 'terrain_grip']   # broken one skipped, non-terrain ignored
    assert z[0]['mu'] == 0.25 and z[0]['sx'] == 2.0 and z[0]['x'] == 2.0


def run(tmp_path, monkeypatch, *extra):
    w = tmp_path / 'w.world'
    w.write_text(WORLD)
    out = tmp_path / 'mask.yaml'
    monkeypatch.setattr(sys, 'argv', ['x', '--world', str(w), '--out', str(out), '--resolution', '0.1',
                                      '--margin', '0.5', *extra])
    g.main()
    meta = yaml.safe_load(out.read_text())
    return meta, np.asarray(Image.open(tmp_path / 'mask.pgm'))


def px(meta, img, x, y):
    ox, oy = meta['origin'][:2]
    h = img.shape[0]
    return int(img[h - 1 - int((y - oy) / meta['resolution']), int((x - ox) / meta['resolution'])])


def test_mask_values_by_friction(tmp_path, monkeypatch):
    meta, img = run(tmp_path, monkeypatch)
    assert meta['mode'] == 'scale' and meta['resolution'] == 0.1
    # ice (mu min): value=(1-0)*(1-0.8)*100=20 -> pixel round(255*0.8)=204; grip -> value 0 -> 255; outside 255
    assert px(meta, img, 2, 2) == 204
    assert px(meta, img, -2, -2) == 255
    assert px(meta, img, 2, -2) == 255


def test_min_speed_zero_caps_at_95(tmp_path, monkeypatch):
    meta, img = run(tmp_path, monkeypatch, '--min-speed', '0')
    assert px(meta, img, 2, 2) == round(255 * (1 - 0.95))


def test_spawn_shifts_zones(tmp_path, monkeypatch):
    meta, img = run(tmp_path, monkeypatch, '--spawn', '2', '2')
    assert px(meta, img, 0, 0) == 204   # ice zone now centred at map origin


def test_align_to_inherits_geometry(tmp_path, monkeypatch):
    Image.fromarray(np.full((30, 40), 205, np.uint8)).save(tmp_path / 'ref.pgm')
    (tmp_path / 'ref.yaml').write_text('image: ref.pgm\nresolution: 0.25\norigin: [-5.0, -4.0, 0]\n')
    meta, img = run(tmp_path, monkeypatch, '--align-to', str(tmp_path / 'ref.yaml'))
    assert img.shape == (30, 40) and meta['resolution'] == 0.25 and meta['origin'] == [-5.0, -4.0, 0]
    assert px(meta, img, 2, 2) == 204


def test_bad_mu_range_and_no_zones_exit(tmp_path, monkeypatch):
    (tmp_path / 'w.world').write_text(WORLD)
    monkeypatch.setattr(sys, 'argv', ['x', '--world', str(tmp_path / 'w.world'), '--out', str(tmp_path / 'm.yaml'),
                                      '--full-speed-mu', '0.1', '--min-speed-mu', '0.5'])
    with pytest.raises(SystemExit):
        g.main()
    (tmp_path / 'e.world').write_text('<sdf/>')
    monkeypatch.setattr(sys, 'argv', ['x', '--world', str(tmp_path / 'e.world'), '--out', str(tmp_path / 'm.yaml')])
    with pytest.raises(SystemExit):
        g.main()
