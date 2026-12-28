"""heightmap_to_terrain: bilinear sampling, mask writer, and end-to-end CLI on a tiny synthetic heightmap."""
import os
import struct
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
pytest.importorskip('PIL')
from PIL import Image  # noqa: E402
import heightmap_to_terrain as ht  # noqa: E402


def test_bilinear_exact_and_midpoint():
    h = np.array([[0.0, 1.0], [2.0, 3.0]])
    assert ht.bilinear(h, np.array([0.0, 1.0, 0.5]), np.array([0.0, 1.0, 0.5])) == pytest.approx([0.0, 3.0, 1.5])


def test_bilinear_clips_out_of_range():
    h = np.array([[0.0, 1.0], [2.0, 3.0]])
    v = ht.bilinear(h, np.array([-5.0]), np.array([0.0]))
    assert np.isfinite(v).all()


def test_write_mask_scale_and_trinary(tmp_path):
    img = np.array([[0, 255]], np.uint8)
    ht.write_mask(str(tmp_path / 's'), img, 0.25, 1.0, 2.0, 'scale')
    ht.write_mask(str(tmp_path / 't'), img, 0.25, 1.0, 2.0, 'trinary')
    s = yaml.safe_load((tmp_path / 's.yaml').read_text())
    t = yaml.safe_load((tmp_path / 't.yaml').read_text())
    assert s['mode'] == 'scale' and s['occupied_thresh'] == 1.0 and s['free_thresh'] == 0.0
    assert t['occupied_thresh'] == 0.65 and t['image'] == 't.pgm'
    assert s['origin'] == [1.0, 2.0, 0]


def run(tmp_path, monkeypatch, png, extra=(), z=4):
    out = str(tmp_path / 'terr')
    monkeypatch.setattr(sys, 'argv', ['x', '--heightmap', str(png), '--out', out, '--size', '100', '100', str(z),
                                      '--res', '2.5', *extra])
    ht.main()
    return out


def read_ply(path):
    with open(path, 'rb') as f:
        n = 0
        while True:
            l = f.readline()
            if l.startswith(b'element vertex'):
                n = int(l.split()[2])
            if l.startswith(b'end_header'):
                break
        return np.frombuffer(f.read(), dtype='<f4').reshape(n, 7)


def test_cli_flat_terrain_has_zero_slope_and_full_speed(tmp_path, monkeypatch, capsys):
    png = tmp_path / 'h.png'
    Image.fromarray(np.full((9, 9), 128, np.uint8)).save(png)
    out = run(tmp_path, monkeypatch, png)
    p = read_ply(out + '.ply')
    assert p[:, 6].max() == pytest.approx(0.0, abs=1e-3)
    assert p[:, 5] == pytest.approx(1.0)
    assert p[:, 2] == pytest.approx(128 / 255 * 4, abs=1e-3)
    speed = np.asarray(Image.open(out + '_speed.pgm'))
    assert (speed == 255).all()
    keep = np.asarray(Image.open(out + '_keepout.pgm'))
    assert (keep == 254).all()
    assert os.path.exists(out + '_elevation.png')
    assert 'terrain' in capsys.readouterr().out


def test_cli_steep_ramp_blocks_and_slows(tmp_path, monkeypatch):
    png = tmp_path / 'h.png'
    # rises 0 -> 255 along +x (columns): 50 m over 100 m => ~26.6 deg
    Image.fromarray(np.tile(np.linspace(0, 255, 9).astype(np.uint8), (9, 1))).save(png)
    out = run(tmp_path, monkeypatch, png, ('--max-deg', '20', '--block-deg', '25', '--min-speed', '0.5'), z=50)
    p = read_ply(out + '.ply')
    mid = p[:, 6][np.abs(p[:, 0]) < 30]
    assert mid.mean() == pytest.approx(26.6, abs=1.5)
    assert p[:, 2].min() < 0.1 and p[:, 2].max() > 49.9
    keep = np.asarray(Image.open(out + '_keepout.pgm'))
    assert (keep == 0).any()
    speed = np.asarray(Image.open(out + '_speed.pgm'))
    assert speed.min() == round(0.5 * 255)


def test_cli_small_terrain_does_not_crash(tmp_path, monkeypatch, capsys):
    png = tmp_path / 'h.png'
    Image.fromarray(np.full((9, 9), 128, np.uint8)).save(png)
    out = str(tmp_path / 'small')
    monkeypatch.setattr(sys, 'argv', ['x', '--heightmap', str(png), '--out', out, '--size', '8', '8', '4',
                                      '--res', '0.5'])
    ht.main()
    assert os.path.exists(out + '.ply') and os.path.exists(out + '_keepout.pgm')
    assert 'spawn' not in capsys.readouterr().out
