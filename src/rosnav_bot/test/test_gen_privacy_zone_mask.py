"""gen_privacy_zone_mask: binary zone mask via the CLI."""
import os
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
pytest.importorskip('PIL')
from PIL import Image  # noqa: E402
import gen_privacy_zone_mask as g  # noqa: E402


def run(tmp_path, monkeypatch, *args):
    out = tmp_path / 'pz.yaml'
    monkeypatch.setattr(sys, 'argv', ['x', '--out', str(out), *args])
    g.main()
    return yaml.safe_load(out.read_text()), np.asarray(Image.open(tmp_path / 'pz.pgm'))


def at(meta, img, x, y):
    ox, oy = meta['origin'][:2]
    return int(img[img.shape[0] - 1 - int((y - oy) / meta['resolution']), int((x - ox) / meta['resolution'])])


def test_auto_fit_square_zone(tmp_path, monkeypatch):
    meta, img = run(tmp_path, monkeypatch, '--center', '1', '2', '--size', '2', '1', '--resolution', '0.05',
                    '--margin', '1')
    assert meta['mode'] == 'scale' and meta['resolution'] == 0.05
    assert set(np.unique(img)) == {0, 100}
    assert at(meta, img, 1.0, 2.0) == 100
    assert at(meta, img, 1.9, 2.4) == 100
    assert at(meta, img, 1.0, 2.7) == 0        # outside in y (half-height 0.5)
    assert at(meta, img, 2.2, 2.0) == 0        # outside in x (half-width 1.0)
    assert (img == 100).sum() * 0.05 ** 2 == pytest.approx(2.0, rel=0.1)


def test_yaw_rotates_zone(tmp_path, monkeypatch):
    meta, img = run(tmp_path, monkeypatch, '--center', '0', '0', '--size', '4', '0.5', '--yaw', '1.5707963')
    assert at(meta, img, 0.0, 1.5) == 100     # long axis now along y
    assert at(meta, img, 1.5, 0.0) == 0


def test_align_to(tmp_path, monkeypatch):
    Image.fromarray(np.full((20, 30), 205, np.uint8)).save(tmp_path / 'm.pgm')
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nresolution: 0.5\norigin: [-3.0, -2.0, 0]\n')
    meta, img = run(tmp_path, monkeypatch, '--center', '0', '0', '--size', '2', '2', '--align-to',
                    str(tmp_path / 'm.yaml'))
    assert img.shape == (20, 30) and meta['origin'] == [-3.0, -2.0, 0]
    assert at(meta, img, 0.1, 0.1) == 100 and at(meta, img, 2.0, 2.0) == 0
