import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import lidar_degeneracy as ld  # noqa: E402


def test_tunnel_degenerate_room_not():
    kt = [ld.analyse3d(f)['log_kappa_t'] for f, _ in ld.tunnel_frames3d(5, n=4)]
    kr = [ld.analyse3d(f)['log_kappa_t'] for f in ld.room_frames3d(5, n=4)]
    assert min(kt) > max(kr)


def test_weak_direction_along_tunnel_axis():
    for f, yaw in ld.tunnel_frames3d(6, n=4):
        w = ld.analyse3d(f)['weak_dir']
        assert abs(np.linalg.norm(w) - 1.0) < 1e-6
        axis = np.array([np.cos(-yaw), np.sin(-yaw), 0.0])      # world x seen from the sensor frame
        assert abs(float(w @ axis)) > np.cos(np.radians(10))


def test_flat_field_loses_x_and_y_not_z():
    a = [ld.analyse3d(f) for f in ld.field_frames3d(1, n=4)]
    wd = np.abs(np.array([x['weak_dir'] for x in a])).mean(0)
    assert wd[2] < 0.05 and wd[0] + wd[1] > 1.0       # weakest direction is horizontal, z stays observable
    assert min(x['log_kappa_t'] for x in a) > 8.0


def test_too_few_points_is_degenerate():
    assert ld.analyse3d(np.zeros((3, 3)))['log_kappa_t'] == float('inf')


def test_planar_api_unchanged():
    assert ld.analyse(np.zeros((3, 2)))['log_kappa'] == float('inf')
    assert 'weak_dir' in ld.analyse(ld.corridor_frames(1, n=1)[0])
