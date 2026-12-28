"""mesh_route pure geometry: Ground sampling, resample, profile, write_mesh (no ROS, no mesh_navigation)."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
pytest.importorskip('PIL')
import mesh_route as mr  # noqa: E402


def ramp_ground(slope=0.5, n=21, size=10.0):
    """Height = slope * (x + size/2): a plane rising along +x."""
    g = mr.Ground.__new__(mr.Ground)
    g.x = np.linspace(-size / 2, size / 2, n)
    g.y = np.linspace(-size / 2, size / 2, n)
    g.h = np.tile(slope * (g.x + size / 2), (n, 1))
    return g


def test_along_is_bilinear_on_a_plane():
    g = ramp_ground()
    pts = np.array([[-5.0, 0.0], [0.0, 1.3], [2.37, -3.1], [5.0, 5.0]])
    assert g.along(pts) == pytest.approx(0.5 * (pts[:, 0] + 5.0), abs=1e-9)


def test_grid_matches_along():
    g = ramp_ground()
    xs, ys = np.array([-2.0, 0.0, 3.0]), np.array([-1.0, 4.0])
    z = g.grid(xs, ys)
    assert z.shape == (2, 3)
    assert z == pytest.approx(0.5 * (xs[None, :] + 5.0) * np.ones((2, 1)))


def test_resample_spacing_and_endpoint():
    pts = np.array([[0.0, 0.0], [3.0, 0.0], [3.0, 4.0]])
    r = resample = mr.resample(pts, 1.0)
    assert r[-1] == pytest.approx([3.0, 4.0])
    assert r[0] == pytest.approx([1.0, 0.0])
    assert len(r) == 7


def test_resample_ignores_z_column():
    pts = np.array([[0, 0, 9.0], [2, 0, -3.0]])
    assert mr.resample(pts, 1.0)[-1] == pytest.approx([2.0, 0.0])


def test_profile_flat_and_ramp():
    flat = ramp_ground(slope=0.0)
    length, climb, slope = mr.profile(flat, np.array([[-3.0, 0.0], [3.0, 0.0]]))
    assert length == pytest.approx(6.0, abs=0.06)
    assert climb == 0.0 and slope == 0.0
    ramp = ramp_ground(slope=0.5)
    length, climb, slope = mr.profile(ramp, np.array([[-3.0, 0.0], [3.0, 0.0]]))
    assert climb == pytest.approx(3.0, abs=0.05)
    assert slope == pytest.approx(np.degrees(np.arctan(0.5)), abs=0.5)


def test_profile_downhill_has_no_climb():
    ramp = ramp_ground(slope=0.5)
    _, climb, slope = mr.profile(ramp, np.array([[3.0, 0.0], [-3.0, 0.0]]))
    assert climb == 0.0
    assert slope > 20


def test_profile_short_path_zero_slope():
    ramp = ramp_ground()
    assert mr.profile(ramp, np.array([[0.0, 0.0], [0.2, 0.0]]))[2] == 0.0


WORLD = """<sdf><world>
<model name="rock_1"><pose>0 0 0.0 0 0 0</pose><link><collision><geometry><sphere><radius>1.0</radius></sphere></geometry></collision></link></model>
<model name="tree_1"><pose>3 3 0.0 0 0 0</pose><link><collision><geometry><cylinder><radius>0.3</radius><length>4</length></cylinder></geometry></collision></link></model>
</world></sdf>"""


def test_write_mesh_ply_counts_and_obstacles(tmp_path, monkeypatch):
    (tmp_path / 'worlds').mkdir()
    (tmp_path / 'worlds' / f'{mr.WORLD}.world').write_text(WORLD)
    monkeypatch.setattr(mr, 'PKG', tmp_path)
    g = ramp_ground(slope=0.0, n=101, size=40.0)
    out = tmp_path / 'm.ply'
    mr.write_mesh(g, np.array([0.0, 0.0]), np.array([3.0, 3.0]), out)
    lines = out.read_text().splitlines()
    nv = int(lines[2].split()[2])
    nf = int(lines[6].split()[2])
    hdr = lines.index('end_header')
    assert len(lines) == hdr + 1 + nv + nf
    verts = np.array([[float(v) for v in l.split()] for l in lines[hdr + 1:hdr + 1 + nv]])
    # rock apex ~1.0 at origin, tree post top 2.0 near (3,3)
    assert verts[:, 2].max() == pytest.approx(2.0, abs=1e-3)
    near_rock = verts[np.hypot(verts[:, 0], verts[:, 1]) < 0.1]
    assert near_rock[:, 2].max() > 0.9
    nx = len(np.unique(verts[:, 0]))
    ny = len(np.unique(verts[:, 1]))
    assert nv == nx * ny and nf == 2 * (nx - 1) * (ny - 1)
    faces = np.array([[int(v) for v in l.split()[1:]] for l in lines[hdr + 1 + nv:]])
    assert faces.max() < nv


def test_params_template_formats():
    s = mr.PARAMS.format(out='/x', steep=0.4, hdiff=0.2)
    assert "/x/mesh.ply" in s and 'threshold: 0.4' in s
