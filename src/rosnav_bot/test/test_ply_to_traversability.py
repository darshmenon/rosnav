"""ply_to_traversability: PLY reader and the offline traversability rule via the CLI (synthetic clouds)."""
import os
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
cv2 = pytest.importorskip('cv2')
import ply_to_traversability as pt  # noqa: E402


def write_ply(path, pts, extra=0):
    pts = np.asarray(pts, '<f4')
    hdr = 'ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n' % len(pts)
    if extra:
        hdr += 'property float view_px\nproperty float view_py\n'
        pts = np.hstack([pts, np.zeros((len(pts), 2), '<f4')])
    with open(path, 'wb') as f:
        f.write((hdr + 'end_header\n').encode())
        f.write(pts.astype('<f4').tobytes())


def test_read_ply_xyz(tmp_path):
    p = np.random.default_rng(0).random((10, 3))
    write_ply(tmp_path / 'a.ply', p)
    assert pt.read_ply(str(tmp_path / 'a.ply')) == pytest.approx(p, abs=1e-6)


def test_read_ply_stops_at_view_props(tmp_path):
    p = np.arange(12, dtype=float).reshape(4, 3)
    write_ply(tmp_path / 'b.ply', p, extra=1)
    out = pt.read_ply(str(tmp_path / 'b.ply'))
    assert out.shape == (4, 3) and out == pytest.approx(p)


def cloud(n_per=8):
    """x in [0,6): flat ground z=0 for x<3, steep wall-like rise afterwards (z = 2*(x-3))."""
    pts = []
    for ix in range(24):
        x0 = ix * 0.25
        z = 0.0 if x0 < 3 else 2.0 * (x0 - 3)
        for iy in range(8):
            for k in range(n_per):
                pts.append([x0 + 0.01 * k, iy * 0.25 + 0.01, z])
    return np.array(pts)


def run(tmp_path, monkeypatch, pts, *extra):
    write_ply(tmp_path / 'c.ply', pts)
    out = str(tmp_path / 'trav')
    monkeypatch.setattr(sys, 'argv', ['x', '--ply', str(tmp_path / 'c.ply'), '--out', out, *extra])
    pt.main()
    meta = yaml.safe_load(open(out + '.yaml'))
    img = cv2.imread(out + '.pgm', cv2.IMREAD_UNCHANGED)
    return meta, img, out


def test_flat_cloud_all_free(tmp_path, monkeypatch, capsys):
    pts = cloud()
    pts[:, 2] = 0.0
    meta, img, out = run(tmp_path, monkeypatch, pts)
    assert set(np.unique(img)) <= {254, 205}
    assert (img == 254).any() and not (img == 0).any()
    assert meta['resolution'] == 0.05 and meta['image'] == 'trav.pgm'
    assert os.path.exists(out + '_elevation.png')
    assert 'blocked=0' in capsys.readouterr().out


def test_steep_region_blocked_flat_region_free(tmp_path, monkeypatch):
    meta, img, _ = run(tmp_path, monkeypatch, cloud())
    ox, oy, res = meta['origin'][0], meta['origin'][1], meta['resolution']
    h = img.shape[0]

    def at(x, y):
        return int(img[h - 1 - int((y - oy) / res), int((x - ox) / res)])
    assert at(1.0, 1.0) == 254
    assert (img == 0).any()
    assert any(at(x, 1.0) == 0 for x in np.arange(3.0, 5.5, 0.1))


def test_sparse_cells_are_unknown(tmp_path, monkeypatch):
    pts = cloud()
    pts = np.vstack([pts, [[7.0, 1.0, 0.0]]])   # single stray point: below --min-points
    meta, img, _ = run(tmp_path, monkeypatch, pts)
    assert (img == 205).any()


def test_step_height_blocks_cell(tmp_path, monkeypatch):
    pts = cloud()
    pts[:, 2] = 0.0
    pts[::7, 2] = 1.0   # large in-cell spread everywhere
    _, img, _ = run(tmp_path, monkeypatch, pts, '--step', '0.25')
    assert (img == 0).any()
