#!/usr/bin/env python3
"""Fault matrix for rosnav_doctor.diagnose(): each injected fault names its cause and no other."""
import importlib.util
import os
import sys

import pytest

_spec = importlib.util.spec_from_file_location(
    'rosnav_doctor_matrix', os.path.join(os.path.dirname(__file__), '..', 'scripts', 'rosnav_doctor.py'))
doc = importlib.util.module_from_spec(_spec)
sys.modules['rosnav_doctor_matrix'] = doc
_spec.loader.exec_module(doc)

HEALTHY = dict(tf_map_odom_age=0.1, tf_odom_base_age=0.05, nav2_active=True,
               odom_hz=50.0, scan_hz=10.0, slam=False)

# cause -> substring that identifies it in a finding message
SIG = {
    'no_odom': 'no odometry',
    'slow_odom': 'odom only',
    'no_scan': 'no laser scan',
    'slow_scan': 'scan only',
    'odom_base_missing': 'odom->base_link TF missing',
    'odom_base_stale': 'odom->base_link TF stale',
    'map_odom_missing': 'map->odom TF missing',
    'map_odom_stale': 'map->odom stale',
    'nav2_inactive': 'lifecycle not active',
    'nav2_unreachable': 'lifecycle manager not reachable',
    'vslam_lost': 'visual tracking LOST',
    'vslam_poor': 'camera frames are poor',
    'map_not_growing': '/map did not grow',
    'costmap_stale': 'costmap stale',
    'no_cmd_vel': 'no cmd_vel published',
    'controller_slow': 'controller rate dropped',
    'high_cpu': 'high CPU load',
    'odom_msgs_stale': 'odom messages stale',
    'scan_msgs_stale': 'scan messages stale',
    'nav_failure': 'planner/BT failure',
}

# name: (snapshot overrides, map_growing, expected causes, expected worst level)
CASES = {
    'no_odom': (dict(odom_hz=0.0), None, {'no_odom'}, 'ERROR'),
    'slow_odom': (dict(odom_hz=2.0), None, {'slow_odom'}, 'WARN'),
    'no_scan': (dict(scan_hz=0.0), None, {'no_scan'}, 'ERROR'),
    'slow_scan': (dict(scan_hz=1.0), None, {'slow_scan'}, 'WARN'),
    'odom_base_missing': (dict(tf_odom_base_age=None), None, {'odom_base_missing'}, 'ERROR'),
    'odom_base_stale': (dict(tf_odom_base_age=3.0), None, {'odom_base_stale'}, 'ERROR'),
    'map_odom_missing': (dict(tf_map_odom_age=None), None, {'map_odom_missing'}, 'ERROR'),
    'map_odom_stale_amcl': (dict(tf_map_odom_age=4.0), None, {'map_odom_stale'}, 'ERROR'),
    'map_odom_stale_slam': (dict(tf_map_odom_age=4.0, slam=True), None, {'map_odom_stale'}, 'ERROR'),
    'nav2_inactive': (dict(nav2_active=False), None, {'nav2_inactive'}, 'ERROR'),
    'nav2_unreachable': (dict(nav2_active=None), None, {'nav2_unreachable'}, 'WARN'),
    'vslam_lost': (dict(vslam_lost=True), None, {'vslam_lost'}, 'ERROR'),
    'vslam_poor': (dict(vslam_health=0.1), None, {'vslam_poor'}, 'WARN'),
    'map_not_growing': (dict(slam=True), False, {'map_not_growing'}, 'WARN'),
    'costmap_stale': (dict(costmap_age=12.0), None, {'costmap_stale'}, 'ERROR'),
    'no_cmd_vel': (dict(cmd_vel_hz=0.0, goal_active=True), None, {'no_cmd_vel'}, 'ERROR'),
    'controller_slow': (dict(controller_hz=4.0), None, {'controller_slow'}, 'WARN'),
    'high_cpu': (dict(cpu_load=1.8), None, {'high_cpu'}, 'WARN'),
    'odom_msgs_stale': (dict(odom_msg_age=6.0), None, {'odom_msgs_stale'}, 'ERROR'),
    'scan_msgs_stale': (dict(scan_msg_age=6.0), None, {'scan_msgs_stale'}, 'ERROR'),
    'nav_failure': (dict(nav_status='failed'), None, {'nav_failure'}, 'ERROR'),
}


def _named(findings):
    msgs = [m for _, m in findings]
    return {c for c, s in SIG.items() if any(s in m for m in msgs)}


@pytest.mark.parametrize('name', list(CASES))
def test_fault_names_only_its_cause(name):
    over, growing, expected, level = CASES[name]
    f = doc.diagnose({**HEALTHY, **over}, map_growing=growing)
    assert _named(f) == expected, f
    assert doc.worst(f) == level
    assert all(lv != 'OK' for lv, _ in f)


def test_healthy_snapshot_has_no_findings():
    assert doc.diagnose(HEALTHY) == [('OK', 'healthy')]
    assert doc.diagnose({**HEALTHY, 'slam': True}, map_growing=True) == [('OK', 'healthy')]
    assert doc.worst(doc.diagnose(HEALTHY)) == 'OK'


def test_healthy_vslam_values_are_quiet():
    assert doc.diagnose({**HEALTHY, 'vslam_lost': False, 'vslam_health': 0.9}) == [('OK', 'healthy')]


def test_boundaries_are_not_flagged():
    f = doc.diagnose({**HEALTHY, 'tf_map_odom_age': doc.TF_STALE_S, 'tf_odom_base_age': doc.TF_STALE_S,
                      'odom_hz': doc.MIN_ODOM_HZ, 'scan_hz': doc.MIN_SCAN_HZ})
    assert f == [('OK', 'healthy')]


def test_amcl_vs_slam_stale_attribution():
    amcl = doc.diagnose({**HEALTHY, 'tf_map_odom_age': 4.0})[0][1]
    slam = doc.diagnose({**HEALTHY, 'tf_map_odom_age': 4.0, 'slam': True})[0][1]
    assert 'AMCL' in amcl and 'SLAM' not in amcl
    assert 'SLAM' in slam and 'AMCL' not in slam


def test_combined_faults_name_each_cause():
    f = doc.diagnose({**HEALTHY, 'odom_hz': 0.0, 'scan_hz': 0.0, 'nav2_active': False})
    assert _named(f) == {'no_odom', 'no_scan', 'nav2_inactive'}


def test_healthy_new_keys_are_quiet():
    h = {**HEALTHY, 'costmap_age': 0.5, 'cmd_vel_hz': 20.0, 'goal_active': True, 'controller_hz': 20.0,
         'cpu_load': 0.4, 'odom_msg_age': 0.02, 'scan_msg_age': 0.1, 'nav_status': 'succeeded'}
    assert doc.diagnose(h) == [('OK', 'healthy')]


def test_idle_cmd_vel_without_goal_is_not_a_fault():
    assert doc.diagnose({**HEALTHY, 'cmd_vel_hz': 0.0, 'goal_active': False}) == [('OK', 'healthy')]


def test_slow_is_not_stale():
    f = doc.diagnose({**HEALTHY, 'odom_hz': 2.0, 'odom_msg_age': 0.4})
    assert _named(f) == {'slow_odom'}
