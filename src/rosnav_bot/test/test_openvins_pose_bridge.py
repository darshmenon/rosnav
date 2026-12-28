#!/usr/bin/env python3
"""Unit tests for scripts/openvins_pose_bridge.py and slam_bridge_common.py.

Pure logic only; no ROS graph needed.
"""
import importlib.util
import math
import os

import numpy as np

_DIR = os.path.join(os.path.dirname(__file__), '..', 'scripts')


def _load(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(_DIR, name + '.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


common = _load('slam_bridge_common')
bridge = _load('openvins_pose_bridge')
RNG = np.random.default_rng(7)


def _rand_T(planar=True):
    yaw = RNG.uniform(-math.pi, math.pi)
    return common.yaw_transform(yaw, *RNG.uniform(-10, 10, 3) * (1, 1, 0 if planar else 1))


def _cov(pos=0.01, rot=0.01):
    c = np.zeros((6, 6))
    c[:3, :3] = np.eye(3) * rot   # OpenVINS: rot first
    c[3:, 3:] = np.eye(3) * pos
    return c.flatten().tolist()


def test_quat_order_xyzw():
    s = math.sqrt(0.5)
    R = common.quat_to_matrix(0.0, 0.0, s, s)  # +90 deg about z
    assert np.allclose(R @ [1, 0, 0], [0, 1, 0])
    assert np.allclose(common.matrix_to_quat(R), (0.0, 0.0, s, s))
    assert np.allclose(common.quat_to_matrix(0, 0, 0, 1), np.eye(3))


def test_quat_matrix_round_trip_random():
    for _ in range(50):
        q = RNG.normal(size=4)
        q /= np.linalg.norm(q)
        if q[3] < 0:
            q = -q
        assert np.allclose(common.matrix_to_quat(common.quat_to_matrix(*q)), q, atol=1e-9)


def test_transform_round_trip_random():
    for _ in range(50):
        T = _rand_T(planar=False)
        T[:3, :3] = common.quat_to_matrix(*RNG.normal(size=4))
        pos, q = common.transform_to_pose(T)
        assert np.allclose(common.make_transform(pos, q), T, atol=1e-9)
        assert np.allclose(common.invert_transform(T) @ T, np.eye(4), atol=1e-9)


def test_compose_recovers_map_to_odom():
    for _ in range(50):
        T_map_odom, T_odom_base, T_imu_base = _rand_T(), _rand_T(), _rand_T()
        T_global_imu = T_map_odom @ T_odom_base @ common.invert_transform(T_imu_base)
        got = bridge.compose_map_to_odom(T_global_imu, T_imu_base, T_odom_base)
        assert np.allclose(got, T_map_odom, atol=1e-9)


def test_compose_identity_extrinsics_yaw():
    T = bridge.compose_map_to_odom(
        common.yaw_transform(0.5, 1, 2), np.eye(4), common.yaw_transform(0.2, 1, 0))
    assert abs(common.yaw_of(T) - 0.3) < 1e-9


def test_hold_decision_stale_lost_recovered_expiry():
    hd = common.hold_decision
    assert hd(10.0, None, 0.5, 5.0) == 'fresh'
    assert hd(10.2, 10.0, 0.5, 5.0) == 'fresh'
    assert hd(11.0, 10.0, 0.5, 5.0) == 'hold'     # stale/lost
    assert hd(15.0, 10.0, 0.5, 5.0) == 'hold'     # boundary
    assert hd(15.1, 10.0, 0.5, 5.0) == 'expired'
    assert hd(15.2, 15.15, 0.5, 5.0) == 'fresh'   # recovered


def test_filter_lifecycle():
    f = bridge.MapOdomFilter(0.5, 5.0)
    assert f.tick(0.0) == ('none', None)
    out = f.update(1.0, common.yaw_transform(0.3, 1, 1), np.eye(4), np.eye(4))
    st, T = f.tick(1.1)
    assert st == 'fresh' and np.allclose(T, out)
    st, T = f.tick(3.0)
    assert st == 'hold' and np.allclose(T, out)
    assert f.tick(7.0) == ('expired', None)
    f.update(7.5, common.yaw_transform(0.3, 1, 1), np.eye(4), np.eye(4))
    assert f.tick(7.6)[0] == 'fresh'


def test_covariance_gating():
    assert bridge.covariance_ok(_cov(0.01, 0.01))
    assert not bridge.covariance_ok(_cov(pos=1.0))
    assert not bridge.covariance_ok(_cov(rot=1.0))
    assert not bridge.covariance_ok([float('nan')] * 36)
    # rot/pos order matters: big pos variance sits in the first block here
    c = np.zeros((6, 6))
    c[:3, :3] = np.eye(3) * 1.0
    assert bridge.covariance_ok(c.flatten(), order='pos_rot') is False
    f = bridge.MapOdomFilter()
    assert f.update(1.0, np.eye(4), np.eye(4), np.eye(4), _cov(pos=5.0)) is None
    assert f.rejected == 1 and f.tick(1.1) == ('none', None)
    assert f.update(1.2, np.eye(4), np.eye(4), np.eye(4), _cov()) is not None


def test_reanchor_no_discontinuity():
    f = bridge.MapOdomFilter()
    T_odom_base = common.yaw_transform(0.4, 2, 1)
    before = f.update(1.0, common.yaw_transform(0.1, 3, 3), np.eye(4), T_odom_base)
    # tracker resets: new arbitrary global frame
    new_global = common.yaw_transform(-2.0, -7, 5)
    cont = f.update(2.0, new_global, np.eye(4), T_odom_base, reset=True)
    assert np.allclose(cont, before, atol=1e-9) and f.resets == 1
    # subsequent motion is still tracked relative to the new anchor
    T2 = T_odom_base @ common.yaw_transform(0.2, 0.5, 0.0)
    G2 = new_global @ common.yaw_transform(0.2, 0.5, 0.0)
    assert np.allclose(f.update(2.1, G2, np.eye(4), T2), before, atol=1e-9)


def test_reset_without_prior_pose_is_plain():
    f = bridge.MapOdomFilter()
    G = common.yaw_transform(1.0, 1, 2)
    out = f.update(1.0, G, np.eye(4), np.eye(4), reset=True)
    assert np.allclose(out, G) and f.resets == 0


def test_jump_in_raw_map_odom_triggers_reanchor():
    f = bridge.MapOdomFilter(jump_threshold_m=1.0, jump_threshold_rad=0.5)
    G = common.yaw_transform(0.2, 1.0, 2.0, 0.0)
    before = f.update(1.0, G, np.eye(4), np.eye(4))
    # tracker silently re-initialised: global frame moved 5 m, odom->base unchanged
    jumped = f.update(1.1, common.yaw_transform(0.2, 6.0, 2.0, 0.0), np.eye(4), np.eye(4))
    assert f.jumps == 1 and f.resets == 1
    assert np.allclose(jumped, before, atol=1e-9)


def test_small_motion_is_not_a_jump_and_rotation_jump_is():
    f = bridge.MapOdomFilter(jump_threshold_m=1.0, jump_threshold_rad=0.5)
    f.update(1.0, common.yaw_transform(0.0, 0.0, 0.0, 0.0), np.eye(4), np.eye(4))
    f.update(1.1, common.yaw_transform(0.05, 0.1, 0.0, 0.0), np.eye(4), np.eye(4))
    assert f.jumps == 0
    f.update(1.2, common.yaw_transform(1.5, 0.1, 0.0, 0.0), np.eye(4), np.eye(4))
    assert f.jumps == 1
    dt, dr = bridge.pose_jump(np.eye(4), common.yaw_transform(0.3, 3.0, 4.0, 0.0))
    assert abs(dt - 5.0) < 1e-9 and abs(dr - 0.3) < 1e-9
