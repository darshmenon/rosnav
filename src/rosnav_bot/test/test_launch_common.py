

def _common():
    import importlib.util, os
    sp = importlib.util.spec_from_file_location('c', os.path.join(os.path.dirname(__file__), '..', 'launch', '_common.py'))
    c = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(c)
    return c


def test_optional_filters_stay_out_of_the_default_cmd_topic():
    import os
    os.environ.setdefault('ROS_LOG_DIR', os.path.join(os.path.dirname(__file__), '..', '..', '..', 'local', 'test_logs'))
    os.makedirs(os.environ['ROS_LOG_DIR'], exist_ok=True)
    c = _common()
    lane = c.twist_chain_node('lane_keeping.py', 'lane_keeping', 'cmd_vel', 'cmd_vel_lane')
    adas = c.twist_chain_node('adas_acc.py', 'adas_acc', 'cmd_vel_lane', 'cmd_vel_adas')
    assert lane.node_executable == 'lane_keeping.py'
    assert _remap(adas, 'cmd_vel_in') == 'cmd_vel_lane' and _remap(adas, 'cmd_vel_out') == 'cmd_vel_adas'
    cbf = c.cbf_node('robot1', ['robot2'])
    assert cbf.node_executable == 'cbf_safety_filter.py'
    assert _remap(cbf, 'cmd_vel_in') == 'cmd_vel_pre_cbf' and _remap(cbf, 'cmd_vel_out') == 'cmd_vel'
    door = c.door_zone_node(['robot1', 'robot2'], '[]')
    assert door.node_executable == 'door_zone_manager.py'
    assert c.gz_camera_follow('diff_drive') is not None


def _remap(node, src):
    for left, right in node._Node__remappings:
        if left[0].text == src:
            return right[0].text
    raise AssertionError(src)


def test_controller_server_listens_on_the_speed_mask_topic():
    import os
    root = os.path.join(os.path.dirname(__file__), '..', 'config')
    checked = 0
    for name in sorted(os.listdir(root)):
        if not name.startswith('nav2') or not name.endswith('.yaml') or name == 'nav2_collision_monitor.yaml':
            continue
        text = open(os.path.join(root, name)).read()
        if '/gs/speed_limit' not in text:
            continue
        head = text.split('controller_plugins', 1)[0]
        assert 'speed_limit_topic: "/gs/speed_limit"' in head, name
        checked += 1
    assert checked >= 11


def test_global_drop_scan_patch_removes_only_the_scan_source():
    import importlib.util, os
    sp = importlib.util.spec_from_file_location('c', os.path.join(os.path.dirname(__file__), '..', 'launch', '_common.py'))
    c = importlib.util.module_from_spec(sp); sp.loader.exec_module(c)
    d = {'global_costmap': {'global_costmap': {'ros__parameters': {'obstacle_layer': {'observation_sources': 'scan points'}}}}}
    assert c.global_drop_scan_patch(d) is True
    assert d['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']['observation_sources'] == 'points'
    assert c.global_drop_scan_patch(d) is False                    # nothing left to drop
    assert c.global_drop_scan_patch({}) is False                   # no global costmap section


def test_global_drop_scan_patch_after_namespacing():
    import importlib.util, os
    sp = importlib.util.spec_from_file_location('c', os.path.join(os.path.dirname(__file__), '..', 'launch', '_common.py'))
    c = importlib.util.module_from_spec(sp); sp.loader.exec_module(c)
    d = {'global_costmap': {'global_costmap': {'ros__parameters': {'obstacle_layer': {
        'observation_sources': 'scan points', 'scan': {'topic': '/robot2/scan'}, 'points': {'topic': '/robot2/points'}}}}}}
    assert c.global_drop_scan_patch(d) is True
    assert d['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']['observation_sources'] == 'points'


def test_fleet_rviz_config_any_robot_count():
    import importlib.util, os
    sp = importlib.util.spec_from_file_location('c', os.path.join(os.path.dirname(__file__), '..', 'launch', '_common.py'))
    _common = importlib.util.module_from_spec(sp); sp.loader.exec_module(_common)
    base = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'rviz', 'multi_robot.rviz')
    for names in (['robot1'], ['robot1', 'robot2', 'robot3'], ['a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i']):
        cfg = _common.fleet_rviz_config(names, base)
        disp = cfg['Visualization Manager']['Displays']
        group = next(d for d in disp if d['Name'] == 'Robot & TF')
        models = [d for d in group['Displays'] if d['Name'].endswith(' Model')]
        assert [m['TF Prefix'] for m in models] == names
        topics = {d['Topic']['Value'] for d in disp if 'Topic' in d}
        for n in names:
            assert f'/{n}/plan' in topics and f'/{n}/scan' in topics
        assert not any(d.get('Name') == 'Sensors' for d in disp)


def test_docking_lifecycle_manager_bond_disabled():
    """Nav2 Humble opennav_docking cannot be re-configured (navigator_bt_xml is
    re-declared), so the docking lifecycle manager must not reset it on a missed bond."""
    import os, re
    p = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'launch', 'multi_robot.launch.py')
    src = open(p).read()
    blk = src[src.index("name='lifecycle_manager_docking'"):]
    blk = blk[:blk.index('docking_actions = [docking_node')]
    assert re.search(r"'bond_timeout':\s*0\.0", blk)


def _load_common():
    import importlib.util, os
    sp = importlib.util.spec_from_file_location('c', os.path.join(os.path.dirname(__file__), '..', 'launch', '_common.py'))
    c = importlib.util.module_from_spec(sp); sp.loader.exec_module(c)
    return c


def _walk(displays):
    for d in displays:
        yield d
        yield from _walk(d.get('Displays', []))


def test_fleet_rviz_config_map_display_cloud_replaces_primary_map_only():
    import os
    c = _load_common()
    base = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'rviz', 'multi_robot.rviz')
    cfg = c.fleet_rviz_config(['robot1', 'robot2'], base)          # default = new behaviour
    ds = list(_walk(cfg['Visualization Manager']['Displays']))
    assert not any(d['Name'] == 'Map' for d in ds)
    clouds = {d['Topic']['Value']: d for d in ds if d['Class'] == 'rviz_default_plugins/PointCloud2'}
    assert set(clouds) == {'/map_viz/free', '/map_viz/occupied'}
    assert all(d['Color Transformer'] == 'FlatColor' for d in clouds.values())
    # costmap displays stay Map displays
    assert any(d['Class'] == 'rviz_default_plugins/Map' and d['Name'] == 'Global Costmap' for d in ds)


def test_fleet_rviz_config_map_display_map_keeps_original_and_rejects_bad_value():
    import os
    import pytest
    c = _load_common()
    base = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'rviz', 'multi_robot.rviz')
    cfg = c.fleet_rviz_config(['robot1'], base, map_display='map')
    ds = list(_walk(cfg['Visualization Manager']['Displays']))
    m = next(d for d in ds if d['Name'] == 'Map')
    assert m['Class'] == 'rviz_default_plugins/Map' and m['Color Scheme'] == 'map'
    assert not any(d['Class'] == 'rviz_default_plugins/PointCloud2' for d in ds)
    with pytest.raises(ValueError):
        c.fleet_rviz_config(['robot1'], base, map_display='bogus')


def test_global_cam_aims_at_the_spawn():
    import math
    import os
    c = _load_common()
    sx, sy, sz, syaw = 1.0, 2.0, 0.0, 0.4
    cx, cy, cz, roll, pitch, yaw = c.global_cam_pose(sx, sy, sz, syaw)
    assert cz == sz + 1.2 and roll == 0.0 and pitch == 0.35
    assert abs(math.hypot(cx - sx, cy - sy) - math.hypot(1.1, 1.3)) < 1e-9
    assert abs(math.atan2(sy - cy, sx - cx) - yaw) < 1e-9
    share = os.path.join(os.path.dirname(__file__), '..')
    model = c.global_cam_sdf_model(sx, sy, sz, syaw, pkg_share=share)
    pose = model.find('pose').text.split()
    assert [round(float(v), 6) for v in pose] == [round(v, 6) for v in (cx, cy, cz, roll, pitch, yaw)]
    assert model.find('.//sensor').get('type') == 'camera'
    assert model.find('.//topic').text == 'global_cam/image'
    text = open(os.path.join(share, 'config', 'gz_bridge_global_cam.yaml')).read()
    assert '/global_cam/image' in text and '/global_cam/camera_info' in text


def test_occupancy_cloud_grid_to_points():
    import importlib.util, os
    sp = importlib.util.spec_from_file_location('oc', os.path.join(os.path.dirname(__file__), '..', 'scripts', 'occupancy_cloud.py'))
    oc = importlib.util.module_from_spec(sp); sp.loader.exec_module(oc)
    # 3x2 grid: row0 = [free, occupied, unknown], row1 = [free, 50 (mid), 100]
    occ, free = oc.grid_to_points([0, 100, -1, 0, 50, 100], 3, 2, 0.5, 1.0, 2.0)
    assert sorted(map(tuple, occ[:, :2].tolist())) == [(1.75, 2.25), (2.25, 2.75)]
    assert sorted(map(tuple, free[:, :2].tolist())) == [(1.25, 2.25), (1.25, 2.75)]
    assert (occ[:, 2] > free[:, 2]).all()
    e_occ, e_free = oc.grid_to_points([-1] * 4, 2, 2, 0.1, 0, 0)
    assert len(e_occ) == 0 and len(e_free) == 0


def test_camera_scan_mode_widens_local_window_and_caps_raytrace(tmp_path):
    import yaml
    _c = _common()
    src = {'local_costmap': {'local_costmap': {'ros__parameters': {
        'rolling_window': True, 'width': 5, 'height': 5,
        'obstacle_layer': {'scan': {'raytrace_max_range': 9.0, 'obstacle_max_range': 9.0}}}}}}
    p = tmp_path / 'n.yaml'
    p.write_text(yaml.safe_dump(src))
    out = _c.apply_camera_scan_mode(str(p), range_max=6.0)
    d = yaml.safe_load(open(out))['local_costmap']['local_costmap']['ros__parameters']
    assert d['width'] == 8 and d['height'] == 8
    assert d['obstacle_layer']['scan']['raytrace_max_range'] == 3.0
    assert d['obstacle_layer']['scan']['obstacle_max_range'] == 6.0
    q = tmp_path / 'e.yaml'
    q.write_text('a: 1\n')
    assert _c.apply_camera_scan_mode(str(q)) == str(q)


def test_vslam_variant_s_is_registered_and_builds_a_valid_node():
    import os
    c = _common()
    node = c.rtabmap_vslam_node(variant='S')           # must not raise
    assert node is not None
    block = open(os.path.join(os.path.dirname(__file__), '..', 'launch', '_common.py')).read()
    block = block[block.index("if variant == 'S':"):]
    block = block[:block.index("if variant == 'C':")]
    assert "'Grid/Sensor': '0'" in block and "'subscribe_scan': True" in block
    assert 'Reg/Strategy' not in block                  # keeps H's visual registration, no ICP
    shared = open(os.path.join(os.path.dirname(__file__), '..', 'launch', '_common.py')).read()
    shared = shared[shared.index("if variant in ('H', 'S'):"):shared.index("if variant == 'S':")]
    assert "'RGBD/MaxLoopClosureDistance': '1.0'" in shared and "'Optimizer/Robust': 'true'" in shared   # H and S


def test_resolve_vslam_variant_auto_picks_s_only_for_camera_scan():
    c = _common()
    assert c.resolve_vslam_variant('auto', 'camera') == 'S'
    assert c.resolve_vslam_variant('auto', 'lidar') == 'H'
    assert c.resolve_vslam_variant('', 'camera') == 'S'
    assert c.resolve_vslam_variant('H', 'camera') == 'H'      # explicit choice wins
    assert c.resolve_vslam_variant('B', 'lidar') == 'B'


def test_gz_bridge_yaml_variants_all_bridge_imu():
    import os
    c = _common()
    cfg = os.path.join(os.path.dirname(__file__), '..', 'config')
    seen = set()
    for lidar in ('2d', '3d'):
        for rgbd in (False, True):
            for imu in (True, False):
                name = c.gz_bridge_yaml(lidar, rgbd, enable_imu=imu)
                seen.add(name)
                assert c.bridge_has_topic(name, '/imu', cfg), name
    assert len(seen) == 4
    assert not c.bridge_has_topic('gz_bridge.yaml', '/nope', cfg)
    assert not c.bridge_has_topic('missing.yaml', '/imu', cfg)
