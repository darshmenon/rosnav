"""pointcloud_filter.filter_cloud (numpy only) and its built-in selftest."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import pointcloud_filter as pf  # noqa: E402

OFF = dict(voxel_size=0, min_range=0, max_range=1e9, z_min=-1e9, z_max=1e9, ground_z=-99.0, min_pts=1)


def f(xyz, **kw):
    return pf.filter_cloud(xyz, **{**OFF, **kw})


def test_selftest_runs(capsys):
    pf.selftest()
    assert 'selftest OK' in capsys.readouterr().out


def test_all_off_is_identity_modulo_nonfinite():
    p = np.array([[1, 2, 3], [np.nan, 0, 0], [4, 5, 6], [0, np.inf, 0]], np.float32)
    assert f(p).tolist() == [[1, 2, 3], [4, 5, 6]]


def test_range_crop():
    p = np.array([[0.1, 0, 0], [1, 0, 0], [5, 0, 0], [50, 0, 0]], float)
    out = f(p, min_range=0.3, max_range=30)
    assert out[:, 0].tolist() == [1, 5]


def test_range_is_horizontal_only():
    assert len(f(np.array([[0.0, 0.0, 10.0]]), min_range=0.3, z_max=20)) == 0


def test_z_crop_and_ground():
    p = np.array([[1, 0, -2], [1, 0, -0.5], [1, 0, 0.0], [1, 0, 2.0], [1, 0, 5.0]], float)
    assert f(p, z_min=-1, z_max=3).shape[0] == 3
    assert f(p, z_min=-1, z_max=3, ground_z=-0.4)[:, 2].tolist() == [0.0, 2.0]


def test_voxel_centroid():
    p = np.array([[0.01, 0.01, 0.01], [0.03, 0.05, 0.07], [1.01, 0, 0]], float)
    out = f(p, voxel_size=0.1)
    assert len(out) == 2
    cent = out[np.argmin(out[:, 0])]
    assert cent == pytest.approx([0.02, 0.03, 0.04], abs=1e-6)


def test_voxel_negative_coords_do_not_merge_across_zero():
    p = np.array([[-0.01, 0, 0], [0.01, 0, 0]], float)
    assert len(f(p, voxel_size=0.1)) == 2


def test_min_pts_drops_sparse_voxels():
    p = np.array([[0.01, 0, 0], [0.02, 0, 0], [0.03, 0, 0], [5, 5, 0]], float)
    out = f(p, voxel_size=0.1, min_pts=2)
    assert len(out) == 1 and out[0, 0] == pytest.approx(0.02, abs=1e-6)


def test_empty_and_all_cropped():
    assert f(np.zeros((0, 3))).shape == (0, 3)
    assert f(np.array([[0.0, 0.0, 0.0]]), voxel_size=0.1, min_range=1).shape == (0, 3)


def test_output_dtype_float32():
    assert f(np.array([[1.0, 1, 1]]), voxel_size=0.1).dtype == np.float32
