#!/usr/bin/env python3
"""
_common.py — Shared launch-file helpers for rosnav_bot.

Used by both slam_nav.launch.py (single robot) and multi_robot.launch.py
(fleet) so that world/Gazebo/RSP/laser-filter/nav2-params boilerplate and
the diff/mecanum/ackermann drive-type selection logic exist in exactly one
place. Installed alongside the other launch files (see CMakeLists.txt's
`install(DIRECTORY launch ...)`), so callers reach it with:

    import os, sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import _common
"""

import os
import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch.actions import ExecuteProcess, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

ROS_DISTRO = os.environ.get('ROS_DISTRO', 'humble')


def models_resource_path(pkg_share: str = None) -> str:
    """Absolute path to share/rosnav_bot/models (parent of model://Depot)."""
    pkg_share = pkg_share or get_package_share_directory('rosnav_bot')
    return os.path.join(pkg_share, 'models')


def with_gz_model_path(action, pkg_share: str = None):
    """Ensure GZ_SIM_RESOURCE_PATH includes vendored models/ (offline Depot),
    models/fuel/ (textured SLAM worlds), and share/ (URDF meshes). sdformat
    rewrites a URDF's package://rosnav_bot/... mesh URIs to model://rosnav_bot/...
    during URDF->SDF conversion, which gz sim can only resolve against a
    resource path one level above pkg_share (i.e. .../share, so
    model://rosnav_bot/meshes/... -> .../share/rosnav_bot/meshes/...). Without
    it gz sim silently drops the mesh (logs an error, robot still spawns) —
    confirmed this was already happening for the mir100 chassis skin before
    this fix; RViz was unaffected since it resolves package:// directly via
    resource_retriever, not this path."""
    pkg_share = pkg_share or get_package_share_directory('rosnav_bot')
    models_dir = models_resource_path(pkg_share)
    fuel_dir = os.path.join(models_dir, 'fuel')
    share_dir = os.path.dirname(pkg_share)
    existing = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    parts = [p for p in existing.split(':') if p]
    for p in (share_dir, models_dir, fuel_dir):
        if p not in parts:
            parts.insert(0, p)
    return GroupAction([
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', ':'.join(parts)),
        action,
    ])


def truthy(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def pulse_env_actions(enabled: bool):
    """Optional ros2_pulse probe: preload libros2_pulse.so into every process this launch starts
    (jsonl logs, read by scripts/pulse_rates.py via fleet_health.py). Not installed -> a warning
    and no change, so the flag is safe to leave on. Returns launch actions to put FIRST."""
    from launch.actions import LogInfo
    from ament_index_python.packages import get_package_prefix, PackageNotFoundError
    if not enabled:
        return []
    try:
        lib = os.path.join(get_package_prefix('ros2_pulse'), 'lib', 'libros2_pulse.so')
    except PackageNotFoundError:
        lib = ''
    if not os.path.isfile(lib):
        return [LogInfo(msg='[pulse] ros2_pulse not installed (apt install ros-humble-ros2-pulse) '
                            '- continuing without it; fleet_health uses its own subscriptions')]
    old = os.environ.get('LD_PRELOAD', '')
    return [
        SetEnvironmentVariable('LD_PRELOAD', f'{old}:{lib}' if old else lib),
        SetEnvironmentVariable('ROS_TOPIC_STATS_FORMAT', 'jsonl'),
        SetEnvironmentVariable('ROS_TOPIC_STATISTICS_PUBLISH_PERIOD', '5.0'),
        SetEnvironmentVariable('ROS_TOPIC_STATS_QUIET', '1'),
        LogInfo(msg=f'[pulse] ros2_pulse attached to all launched processes ({lib})'),
    ]


def resolve_gazebo_world_name(world_path: str) -> str:
    """Read the <world name="..."> attribute from an SDF file; fall back to the filename stem."""
    fallback = os.path.splitext(os.path.basename(world_path))[0]
    try:
        root = ET.parse(os.path.expanduser(world_path)).getroot()
    except (ET.ParseError, OSError):
        return fallback

    if root.tag == 'world' and root.get('name'):
        return root.get('name')

    world = root.find('world')
    if world is not None and world.get('name'):
        return world.get('name')

    return fallback


def urdf_filename_for(drive_type: str, robot_model: str = 'custom') -> str:
    if robot_model in ('mir100', 'husky'):
        if drive_type != 'diff':
            print(f'[rosnav_bot] robot_model={robot_model} only supported for drive_type:=diff '
                  f'(got drive_type:={drive_type}) — ignoring robot_model')
        elif robot_model == 'mir100':
            return 'robot_mir100.urdf.xacro'
        else:
            return 'robot_husky.urdf.xacro'
    if drive_type == 'mecanum':
        return 'robot_mecanum.urdf.xacro'
    if drive_type == 'ackermann':
        return 'robot_ackermann.urdf.xacro'
    return 'robot.urdf.xacro'


def nav2_params_filename(controller: str, drive_type: str, ros_distro: str = None) -> str:
    """Pick the single-robot nav2 params file for a drive_type/controller/distro combo."""
    ros_distro = ros_distro or ROS_DISTRO
    if controller in ('mppi', 'rpp', 'regulated_pure_pursuit', 'pure_pursuit', 'rotation_shim', 'shim', 'graceful') and (
            drive_type in ('ackermann', 'mecanum') or ros_distro == 'jazzy'):
        import sys
        print(f"[nav2_params] WARNING: controller:={controller} is ignored for "
              f"drive_type={drive_type} on {ros_distro}; that setup uses its own params "
              f"file, so a benchmark labelled '{controller}' will not test it.",
              file=sys.stderr)
    if drive_type == 'ackermann':
        return 'nav2_params_ackermann.yaml'
    # Jazzy's params file already defaults to MPPI; the controller switch only
    # applies on Humble, which defaults to DWB.
    if ros_distro == 'jazzy':
        return 'nav2_params_mecanum_jazzy.yaml' if drive_type == 'mecanum' else 'nav2_params_jazzy.yaml'
    if drive_type == 'mecanum':
        return 'nav2_params_mecanum.yaml'
    if controller == 'mppi':
        return 'nav2_params_mppi.yaml'
    # 'rpp'/'regulated_pure_pursuit': carrot-chasing pursuit controller, the
    # third point of comparison alongside DWB (rollout) and MPPI (optimization).
    if controller in ('rpp', 'regulated_pure_pursuit', 'pure_pursuit'):
        return 'nav2_params_rpp.yaml'
    # rotate-in-place shim wrapping RPP, and the smooth-curvature graceful controller
    if controller in ('rotation_shim', 'shim'):
        return 'nav2_params_rotation_shim.yaml'
    if controller == 'graceful':
        return 'nav2_params_graceful.yaml'
    return 'nav2_params.yaml'


def patch_pkg_share_placeholder(raw_params_path: str, pkg_share: str) -> str:
    """Replace the replace_with_pkg_share placeholder with an absolute path;
    returns the path to a temp file containing the patched YAML."""
    with open(raw_params_path) as f:
        patched = re.sub(r'replace_with_pkg_share', pkg_share.replace('\\', '/'), f.read())
    out_path = f'/tmp/diff_drive_nav2_patched_{os.getpid()}_{os.path.basename(raw_params_path)}'
    with open(out_path, 'w') as f:
        f.write(patched)
    return out_path


_PLANNERS = {
    'navfn': {'plugin': 'nav2_navfn_planner/NavfnPlanner', 'tolerance': 0.5,
              'use_astar': True, 'allow_unknown': True},
    'navfn_dijkstra': {'plugin': 'nav2_navfn_planner/NavfnPlanner', 'tolerance': 0.5,
                       'use_astar': False, 'allow_unknown': True},
    # A* that never plans through unknown cells: frontier goals sit on the unknown boundary and
    # navfn(allow_unknown) then often fails with "Failed to create a plan from potential".
    'navfn_known': {'plugin': 'nav2_navfn_planner/NavfnPlanner', 'tolerance': 1.0,
                    'use_astar': True, 'allow_unknown': False},
    'smac2d': {'plugin': 'nav2_smac_planner/SmacPlanner2D', 'tolerance': 0.5,
               'allow_unknown': True, 'downsample_costmap': False,
               'max_iterations': 1000000, 'cost_travel_multiplier': 2.0,
               'use_final_approach_orientation': False},
    'thetastar': {'plugin': 'nav2_theta_star_planner/ThetaStarPlanner',
                  'how_many_corners': 8, 'w_euc_cost': 1.0, 'w_traversal_cost': 2.0,
                  'w_heuristic_cost': 1.0},
}


def apply_planner(params_path: str, planner: str) -> str:
    """Rewrite planner_server.GridBased in a patched nav2 params file for planner:=…
    ('navfn' default = file untouched). Returns the (possibly new) params path."""
    planner = (planner or 'navfn').strip().lower()
    if planner == 'navfn':
        return params_path
    if planner not in _PLANNERS:
        raise ValueError(f"planner:={planner} unknown; choose from {sorted(_PLANNERS)}")
    import yaml
    with open(params_path) as f:
        data = yaml.safe_load(f)
    ps = data['planner_server']['ros__parameters']
    ps['planner_plugins'] = ['GridBased']
    ps['GridBased'] = dict(_PLANNERS[planner])
    out_path = params_path.replace('.yaml', f'_{planner}.yaml')
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f)
    print(f'[nav2_params] planner:={planner} -> {ps["GridBased"]["plugin"]} ({out_path})')
    return out_path


def apply_spawn_initial_pose(params_path: str, x, y, yaw) -> str:
    """Point AMCL's static initial pose at the robot's actual spawn pose (the file's
    default is one fixed point, wrong for every world/spawn that differs from it)."""
    import yaml
    with open(params_path) as f:
        data = yaml.safe_load(f)
    amcl = data.get('amcl', {}).get('ros__parameters')
    if amcl is None:
        return params_path
    # nav2 AMCL reads the nested `initial_pose.{x,y,z,yaw}` — the flat `initial_pose_x`
    # keys in nav2_params.yaml are ignored (AMCL then starts at 0,0,0).
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = dict(x=float(x), y=float(y), z=0.0, yaw=float(yaw))
    out_path = params_path.replace('.yaml', '_spawnpose.yaml')
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f)
    print(f'[nav2_params] AMCL initial pose -> spawn ({float(x):.2f}, {float(y):.2f}, yaw {float(yaw):.2f})')
    return out_path


_FILTER_PLUGINS = ('keepout_filter', 'speed_filter', 'binary_filter', 'dynobs_keepout_filter')


def strip_inert_filters(params_path: str, enabled) -> str:
    """Drop costmap filter plugins whose mask/info publisher is not running.

    Loaded-but-inert KeepoutFilter/SpeedFilter/BinaryFilter plugins (no filter_info publisher)
    warn "Filter mask was not received" forever, and with them loaded the controller_server's TF
    listener stops getting map->odom after a few seconds ("Transform data too old" -> every goal
    instantly "reached" -> robot never moves). Verified: removing them gave 0 TF errors vs 3000+.
    `enabled` = filter plugin names to keep. Returns the (possibly new) params path.
    """
    drop = [f for f in _FILTER_PLUGINS if f not in set(enabled)]
    import yaml
    with open(params_path) as f:
        data = yaml.safe_load(f)
    changed = False
    for node in ('local_costmap', 'global_costmap'):
        try:
            plugins = data[node][node]['ros__parameters']['plugins']
        except (KeyError, TypeError):
            continue
        kept = [p for p in plugins if p not in drop]
        if kept != plugins:
            data[node][node]['ros__parameters']['plugins'] = kept
            changed = True
    if not changed:
        return params_path
    out_path = params_path.replace('.yaml', '_nofilt.yaml')
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f)
    print(f'[nav2_params] costmap filters not enabled -> removed {drop} from plugin lists '
          f'(keeping {sorted(set(enabled) & set(_FILTER_PLUGINS))}) ({out_path})')
    return out_path


def apply_camera_scan_mode(params_path: str, range_max: float = 6.0) -> str:
    """Nav2 params for scan_source:=camera (90 deg FOV, no 360 deg lidar). Returns the new params path.

    Local costmap rolling window grows to 8 m so the robot remembers what it saw while turning; the
    obstacle layer's `scan` source raytraces no farther than 3 m, so a narrow view cannot clear far cells
    it never saw. The global costmap is left alone.
    """
    import yaml
    with open(params_path) as f:
        data = yaml.safe_load(f)
    changed = []
    lc = data.get('local_costmap', {}).get('local_costmap', {}).get('ros__parameters', {})
    if lc.get('rolling_window'):
        lc['width'] = max(int(lc.get('width', 5)), 8)
        lc['height'] = max(int(lc.get('height', 5)), 8)
        changed.append('local window 8 m')
    for cm in ('local_costmap', 'global_costmap'):
        src = (data.get(cm, {}).get(cm, {}).get('ros__parameters', {}).get('obstacle_layer', {}) or {}).get('scan')
        if isinstance(src, dict):
            src['raytrace_max_range'] = min(float(src.get('raytrace_max_range', 3.0)), 3.0)
            src['obstacle_max_range'] = min(float(src.get('obstacle_max_range', 2.5)), float(range_max))
            changed.append(f'{cm} scan raytrace <= 3 m')
    if not changed:
        return params_path
    out_path = params_path.replace('.yaml', '_camscan.yaml')
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f)
    print(f'[nav2_params] scan_source:=camera -> {", ".join(changed)} ({out_path})')
    return out_path


def odom_scan_cloud_patch(data: dict, cloud_topic: str = '/scan_odom_cloud',
                          sensor_frame: str = 'base_link') -> bool:
    """In-place: point the LOCAL costmap's obstacle layer at a PointCloud2 already in the odom frame.

    Replaces its `scan` LaserScan source with `scan_cloud` (topic `cloud_topic`, `sensor_frame` for the
    raytrace origin). Produced by scripts/scan_to_odom_cloud.py. Only the local costmap is touched:
    bisecting the controller_server map->odom freeze (2026-11-01) implicated the local obstacle layer's
    tf2 MessageFilter on a LaserScan, and the global costmap lives in planner_server.
    Returns True when the params had a `scan` source to replace.
    """
    try:
        layer = data['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']
    except (KeyError, TypeError):
        return False
    src = layer.get('observation_sources', '')
    names = src.split() if isinstance(src, str) else list(src)
    if 'scan' not in names:
        return False
    old = layer.get('scan', {})
    layer['observation_sources'] = ' '.join('scan_cloud' if n == 'scan' else n for n in names)
    layer['scan_cloud'] = {
        'topic': cloud_topic, 'data_type': 'PointCloud2', 'sensor_frame': sensor_frame,
        'clearing': True, 'marking': True,
        'min_obstacle_height': 0.0, 'max_obstacle_height': 2.0,
        'raytrace_max_range': old.get('raytrace_max_range', 3.0),
        'raytrace_min_range': old.get('raytrace_min_range', 0.0),
        'obstacle_max_range': old.get('obstacle_max_range', 2.5),
        'obstacle_min_range': old.get('obstacle_min_range', 0.0),
    }
    return True


LITE_CAPS = {'controller_frequency': 10.0, 'update_frequency': 2.0, 'publish_frequency': 1.0,
             'expected_planner_frequency': 1.0}


def lite_profile_patch(data: dict) -> list:
    """In-place: cap Nav2 loop rates for small CPUs (Raspberry Pi class). Only ever LOWERS a value.

    EasyNav's Nav2 comparison on a Pi 4 needed composition and slower rates to run at all; this is the
    same idea as one switch (`profile:=lite`, which also turns on use_composition). Returns the list of
    'section.key old->new' changes so the launch file can log exactly what was cut.
    """
    changed = []

    def walk(node, path):
        if not isinstance(node, dict):
            return
        for k, v in node.items():
            if k in LITE_CAPS and isinstance(v, (int, float)) and not isinstance(v, bool) and v > LITE_CAPS[k]:
                changed.append(f"{'.'.join(path)}.{k} {v}->{LITE_CAPS[k]}")
                node[k] = LITE_CAPS[k]
            else:
                walk(v, path + [str(k)])
    walk(data, [])
    return changed


def apply_lite_profile(params_path: str) -> str:
    """File version of lite_profile_patch. Returns the (possibly new) params path."""
    import yaml
    with open(params_path) as f:
        data = yaml.safe_load(f)
    changed = lite_profile_patch(data)
    if not changed:
        return params_path
    out_path = params_path.replace('.yaml', '_lite.yaml')
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f)
    print(f'[nav2_params] profile:=lite lowered {len(changed)} rates ({out_path}):')
    for c in changed:
        print(f'[nav2_params]   {c}')
    return out_path


def use_odom_scan_cloud(params_path: str, cloud_topic: str = '/scan_odom_cloud') -> str:
    """File version of odom_scan_cloud_patch for the single-robot launch. Returns the (possibly new)
    params path."""
    import yaml
    with open(params_path) as f:
        data = yaml.safe_load(f)
    if not odom_scan_cloud_patch(data, cloud_topic):
        return params_path
    out_path = params_path.replace('.yaml', '_scancloud.yaml')
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f)
    print(f'[nav2_params] local costmap obstacle_layer: scan -> scan_cloud ({cloud_topic}, odom frame) ({out_path})')
    return out_path


def global_drop_scan_patch(data: dict) -> bool:
    """In-place: remove the LaserScan `scan` source from the GLOBAL costmap's obstacle layer.

    Found 2026-11-18 (plan_probe, concepts.md 9.10): after a few minutes planner_server's view of the robot pose
    froze, so every /plan started at the same stale pose (plan[0] constant while the robot drove 1 m+), DWB pruned
    them to '0 poses' and exploration stalled at about 30%. Same family as the controller_server freeze whose
    cause was a LaserScan tf2 MessageFilter; this is the one place that still has one (map frame, planner_server).
    Obstacles still reach the planner through the local costmap and the static map. Returns True if changed.
    """
    try:
        layer = data['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']
    except (KeyError, TypeError):
        return False
    src = layer.get('observation_sources', '')
    names = src.split() if isinstance(src, str) else list(src)
    if 'scan' not in names:
        return False
    layer['observation_sources'] = ' '.join(n for n in names if n != 'scan')
    return True


def drop_global_scan(params_path: str) -> str:
    """File version of global_drop_scan_patch. Returns the (possibly new) params path."""
    import yaml
    with open(params_path) as f:
        data = yaml.safe_load(f)
    if not global_drop_scan_patch(data):
        return params_path
    out_path = params_path.replace('.yaml', '_noglobalscan.yaml')
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f)
    print(f'[nav2_params] global costmap obstacle_layer: LaserScan source dropped ({out_path})')
    return out_path


SPEED_KEYS = ('max_vel_x', 'max_speed_xy', 'vx_max', 'desired_linear_vel')


def max_speed_patch(data: dict, speed: float) -> list:
    """In-place: set the forward speed caps of the local controller (DWB / MPPI / RPP) to `speed` m/s.
    Defaults cap at 0.15 m/s (outdoor-heightmap safe), which is too slow to cross a room in a benchmark."""
    changed = []

    def walk(node, path):
        if not isinstance(node, dict):
            return
        for k, v in node.items():
            if k in SPEED_KEYS and isinstance(v, (int, float)) and not isinstance(v, bool) and v != speed:
                changed.append(f"{'.'.join(path)}.{k} {v}->{speed}")
                node[k] = float(speed)
            elif k == 'max_velocity' and isinstance(v, list) and v and v[0] != speed:
                changed.append(f"{'.'.join(path)}.{k}[0] {v[0]}->{speed}")
                v[0] = float(speed)
            else:
                walk(v, path + [str(k)])
    walk(data, [])
    return changed


def dwb_footprint_patch(data: dict) -> list:
    """In-place: make DWB score the whole footprint (ObstacleFootprint) instead of only the centre cell (BaseObstacle)."""
    changed = []

    def walk(node, path):
        if not isinstance(node, dict):
            return
        critics = node.get('critics')
        if isinstance(critics, list) and 'BaseObstacle' in critics:
            critics[critics.index('BaseObstacle')] = 'ObstacleFootprint'
            node['ObstacleFootprint.scale'] = node.pop('BaseObstacle.scale', 0.02)
            changed.append('.'.join(path))
        for k, v in node.items():
            walk(v, path + [str(k)])
    walk(data, [])
    return changed


def apply_dwb_footprint(params_path: str) -> str:
    """File version of dwb_footprint_patch. Returns the (possibly new) params path."""
    import yaml
    with open(params_path) as f:
        data = yaml.safe_load(f)
    changed = dwb_footprint_patch(data)
    if not changed:
        print(f'[nav2_params] dwb_footprint:=true but no DWB BaseObstacle critic in {params_path}')
        return params_path
    out_path = params_path.replace('.yaml', '_fp.yaml')
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f)
    print(f'[nav2_params] dwb_footprint: ObstacleFootprint replaces BaseObstacle in {changed} ({out_path})')
    return out_path


def apply_max_speed(params_path: str, speed: float) -> str:
    """File version of max_speed_patch. Returns the (possibly new) params path."""
    import yaml
    with open(params_path) as f:
        data = yaml.safe_load(f)
    changed = max_speed_patch(data, speed)
    if not changed:
        return params_path
    out_path = params_path.replace('.yaml', f'_v{speed:g}.yaml')
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f)
    print(f'[nav2_params] max_speed:={speed:g} m/s changed {len(changed)} caps ({out_path}):')
    for c in changed:
        print(f'[nav2_params]   {c}')
    return out_path


def gazebo_server_action(world_path: str, pkg_share: str = None):
    ros_gz_share = get_package_share_directory('ros_gz_sim')
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': f'-r -s -v1 {world_path}',
            'on_exit_shutdown': 'true',
        }.items(),
    )
    return with_gz_model_path(gz, pkg_share)


def _indent_xml(elem, level=0):
    """Small ElementTree indentation helper for generated runtime SDF files."""
    i = '\n' + level * '  '
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = i + '  '
        for child in elem:
            _indent_xml(child, level + 1)
        if not child.tail or not child.tail.strip():
            child.tail = i
    if level and (not elem.tail or not elem.tail.strip()):
        elem.tail = i


def robot_sdf_from_xacro(pkg_share: str, urdf_path: str, *, namespace='',
                         lidar_type='2d', lidar3d_height='0.25',
                         lidar3d_vfov_deg='10', enable_camera='false',
                         enable_rgbd='false', runtime_dir=None) -> ET.Element:
    """Render the selected robot xacro and convert it to an SDF <model>.

    Gazebo Sim has a long-standing issue where sensors on dynamically spawned
    entities can be missed by sensor systems. Baking the robot model into the
    world before gz sim starts avoids that path for single-robot launches.
    """
    runtime_dir = runtime_dir or tempfile.mkdtemp(prefix='rosnav_baked_robot_')
    os.makedirs(runtime_dir, exist_ok=True)
    urdf_out = os.path.join(runtime_dir, 'robot.urdf')

    xacro_cmd = [
        'xacro',
        urdf_path,
        f'namespace:={namespace}',
        f'lidar_type:={lidar_type}',
        f'lidar3d_height:={lidar3d_height}',
        f'lidar3d_vfov_deg:={lidar3d_vfov_deg}',
        f'enable_camera:={enable_camera}',
        f'enable_rgbd:={enable_rgbd}',
    ]
    urdf_text = subprocess.check_output(xacro_cmd, text=True)
    with open(urdf_out, 'w') as f:
        f.write(urdf_text)

    sdf_text = subprocess.check_output(['gz', 'sdf', '-p', urdf_out], text=True)
    sdf_root = ET.fromstring(sdf_text)
    model = sdf_root.find('model') if sdf_root.tag == 'sdf' else None
    if model is None:
        raise RuntimeError(f'gz sdf conversion did not produce an SDF model for {urdf_path}')
    return model


def global_cam_pose(spawn_x, spawn_y, spawn_z=0.0, spawn_yaw=0.0):
    """3/4 overview pose aimed at the robot spawn — good for AMR recording."""
    import math
    sx, sy, sz, syaw = float(spawn_x), float(spawn_y), float(spawn_z), float(spawn_yaw)
    # Camera sits ~1.1 m forward and 1.3 m to the robot's right, ~1.2 m up
    # (matches the working manual recording pose from skin tests).
    forward, side, height = 1.1, -1.3, 1.2
    cx = sx + forward * math.cos(syaw) - side * math.sin(syaw)
    cy = sy + forward * math.sin(syaw) + side * math.cos(syaw)
    cz = sz + height
    # Look toward the robot: yaw at spawn, mild pitch down.
    look_yaw = math.atan2(sy - cy, sx - cx)
    pitch = 0.35
    return cx, cy, cz, 0.0, pitch, look_yaw


def global_cam_sdf_model(spawn_x, spawn_y, spawn_z=0.0, spawn_yaw=0.0, pkg_share: str = None):
    """Build a static global_cam SDF <model> element aimed at the robot spawn."""
    pkg_share = pkg_share or get_package_share_directory('rosnav_bot')
    sdf_path = os.path.join(pkg_share, 'models', 'global_cam', 'model.sdf')
    if not os.path.isfile(sdf_path):
        # Source-tree fallback when running before install/symlink catches up.
        src_fallback = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            'models', 'global_cam', 'model.sdf')
        sdf_path = src_fallback if os.path.isfile(src_fallback) else sdf_path
    root = ET.parse(sdf_path).getroot()
    model = root if root.tag == 'model' else root.find('model')
    if model is None:
        raise RuntimeError(f'No <model> in {sdf_path}')
    # Detach from parsed tree so we can append into another document.
    model = ET.fromstring(ET.tostring(model))
    cx, cy, cz, roll, pitch, yaw = global_cam_pose(spawn_x, spawn_y, spawn_z, spawn_yaw)
    pose = model.find('pose')
    if pose is None:
        pose = ET.Element('pose')
        model.insert(0, pose)
    pose.text = f'{cx} {cy} {cz} {roll} {pitch} {yaw}'
    return model


def spawn_global_cam_node(gazebo_world_name, spawn_x, spawn_y, spawn_z=0.0, spawn_yaw=0.0,
                          pkg_share: str = None):
    """Dynamic-spawn path for global_cam when spawn_mode:=dynamic."""
    pkg_share = pkg_share or get_package_share_directory('rosnav_bot')
    sdf_path = os.path.join(pkg_share, 'models', 'global_cam', 'model.sdf')
    cx, cy, cz, roll, pitch, yaw = global_cam_pose(spawn_x, spawn_y, spawn_z, spawn_yaw)
    # ros_gz_sim create uses degrees for R/P/Y flags.
    import math
    return Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', str(gazebo_world_name),
            '-file', sdf_path,
            '-name', 'global_cam',
            '-x', str(cx), '-y', str(cy), '-z', str(cz),
            '-R', str(math.degrees(roll)),
            '-P', str(math.degrees(pitch)),
            '-Y', str(math.degrees(yaw)),
        ],
        output='screen',
    )


RENDER_METAL, RENDER_ROUGH = 0.25, 0.55


def apply_render_quality(world, mode='off'):
    """Visual-only upgrade of a parsed SDF <world> (ElementTree), in place. mode 'off' does nothing.

    'high': a <scene> with ambient light, a sky colour and shadows (only if the world has none), shadows on every
    directional light plus one soft fill light, and PBR metalness/roughness on every visual material that already has a
    colour (the robot, the ground, the walls). Only <visual>, <light> and <scene> elements are added or edited: collision,
    inertial, joints, poses, physics and plugins are never touched (tests/test_render_quality.py compares them byte for byte).
    Render engine ogre2 is already what the worlds ask for. Costs: docs/RENDER_QUALITY.md. Camera images change (light, PBR),
    so camera-based benchmarks are not comparable across the flag; lidar and ground truth are unaffected.
    """
    if mode in ('', 'off', None):
        return world
    if mode != 'high':
        raise ValueError(f"render_quality must be 'off' or 'high', got {mode!r}")
    if world.find('scene') is None:
        scene = ET.SubElement(world, 'scene')
        ET.SubElement(scene, 'ambient').text = '0.45 0.45 0.45 1'
        ET.SubElement(scene, 'background').text = '0.62 0.74 0.88 1'
        ET.SubElement(scene, 'shadows').text = 'true'
    have_directional = False
    for light in world.findall('light'):
        if light.get('type') == 'directional':
            have_directional = True
            cs = light.find('cast_shadows')
            if cs is None:
                cs = ET.SubElement(light, 'cast_shadows')
            cs.text = 'true'
    if have_directional and world.find("light[@name='render_fill']") is None:
        fill = ET.SubElement(world, 'light', {'name': 'render_fill', 'type': 'directional'})
        ET.SubElement(fill, 'cast_shadows').text = 'false'
        ET.SubElement(fill, 'direction').text = '0.4 -0.3 -0.6'
        ET.SubElement(fill, 'diffuse').text = '0.35 0.35 0.4 1'
        ET.SubElement(fill, 'specular').text = '0 0 0 1'
    for visual in world.iter('visual'):
        mat = visual.find('material')
        if mat is None or mat.find('pbr') is not None or mat.find('diffuse') is None:
            continue
        metal = ET.SubElement(ET.SubElement(mat, 'pbr'), 'metal')
        ET.SubElement(metal, 'metalness').text = str(RENDER_METAL)
        ET.SubElement(metal, 'roughness').text = str(RENDER_ROUGH)
    return world


def baked_robot_world(world_path: str, pkg_share: str, robot_name: str, x, y, z, yaw,
                      *, urdf_path: str, namespace='', lidar_type='2d',
                      lidar3d_height='0.25', lidar3d_vfov_deg='10',
                      enable_camera='false', enable_rgbd='false',
                      global_cam: bool = False, render_quality: str = 'off') -> str:
    """Return a temp world path with the robot model inserted before startup."""
    runtime_dir = tempfile.mkdtemp(prefix='rosnav_baked_world_')
    world_src = os.path.expanduser(world_path)
    tree = ET.parse(world_src)
    root = tree.getroot()
    world = root if root.tag == 'world' else root.find('world')
    if world is None:
        raise RuntimeError(f'No <world> element found in {world_src}')

    model = robot_sdf_from_xacro(
        pkg_share,
        urdf_path,
        namespace=namespace,
        lidar_type=lidar_type,
        lidar3d_height=lidar3d_height,
        lidar3d_vfov_deg=lidar3d_vfov_deg,
        enable_camera=enable_camera,
        enable_rgbd=enable_rgbd,
        runtime_dir=runtime_dir,
    )
    model.set('name', robot_name)
    pose = model.find('pose')
    if pose is None:
        pose = ET.Element('pose')
        model.insert(0, pose)
    pose.text = f'{x} {y} {z} 0 0 {yaw}'
    world.append(model)

    if global_cam:
        world.append(global_cam_sdf_model(x, y, z, yaw, pkg_share=pkg_share))

    apply_render_quality(world, render_quality)         # visuals only; 'off' (default) changes nothing

    # Some world files rely on relative model paths; keep the generated file
    # near a copy of the original as a conservative fallback for those paths.
    shutil.copy2(world_src, os.path.join(runtime_dir, os.path.basename(world_src)))
    out_path = os.path.join(runtime_dir, f'baked_{os.path.basename(world_src)}')
    _indent_xml(root)
    tree.write(out_path, encoding='utf-8', xml_declaration=True)
    return out_path


def gazebo_client_action(pkg_share: str = None):
    ros_gz_share = get_package_share_directory('ros_gz_sim')
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-g'}.items(),
    )
    return with_gz_model_path(gz, pkg_share)


def rsp_include(pkg_share: str, urdf_path, frame_prefix='', namespace='', lidar_type='2d',
                 lidar3d_height='0.25', lidar3d_vfov_deg='10', enable_camera='false',
                 enable_rgbd='false'):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'rsp.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'urdf': urdf_path,
            'frame_prefix': frame_prefix,
            'namespace': namespace,
            'lidar_type': lidar_type,
            'lidar3d_height': lidar3d_height,
            'lidar3d_vfov_deg': lidar3d_vfov_deg,
            'enable_camera': enable_camera,
            'enable_rgbd': enable_rgbd,
        }.items(),
    )


def laser_filter_node(pkg_share: str, namespace: str = '', *,
                      filtered_out: str = 'scan'):
    """scan_raw → cleaned LaserScan on filtered_out (default /scan)."""
    return Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        namespace=namespace or None,
        parameters=[os.path.join(pkg_share, 'config', 'laser_filters.yaml'),
                    {'use_sim_time': True}],
        remappings=[('scan', 'scan_raw'), ('scan_filtered', filtered_out)],
        output='screen',
    )


def scan_quality_gate_node(namespace: str = '', *,
                           mode: str = 'gate',
                           scan_in: str = 'scan_pre',
                           scan_out: str = 'scan',
                           inf_is_free: bool = False):
    """Drop malformed LaserScans so SLAM / Nav2 never see them.

    Typical chain: scan_raw → laser_filters → scan_pre → gate → scan.
    """
    params = {
        'use_sim_time': True,
        'mode': mode,
        'scan_in': scan_in,
        'scan_out': scan_out,
        # A robot facing a long corridor or an open room sees >50% out-of-range (NaN) beams; with the
        # default 0.50 the gate dropped EVERY scan from such a pose, SLAM starved, map->odom went stale
        # and exploration deadlocked (hospital corridor end 51% NaN, cafe spawn). Out-of-range beams are
        # valid "free" information, so only reject near-empty scans (min_valid_beams / min_valid_ratio).
        'max_nan_ratio': 0.97,
        # scan_source:=camera: a 90 deg view across an open room is ~100% +inf and still a good scan
        'inf_is_free': bool(inf_is_free),
    }
    if namespace:
        # TF frame ids aren't topics — node namespacing doesn't prefix them,
        # so do it explicitly (map stays global; odom/base_link are per-robot).
        params['odom_frame'] = f'{namespace}/odom'
        params['base_frame'] = f'{namespace}/base_link'
    return Node(
        package='rosnav_bot',
        executable='scan_quality_gate.py',
        name='scan_quality_gate',
        namespace=namespace or None,
        parameters=[params],
        output='screen',
    )


def localization_filter_node(pkg_share: str, namespace: str = '', filter_type: str = 'ekf'):
    """robot_localization EKF or UKF fusing wheel odom + IMU; sole odom->base_link
    TF broadcaster (the gz DiffDrive/Mecanum/Ackermann plugins are routed
    to an unbridged tf_wheel_raw topic instead — see gazebo_control*.xacro).

    ekf_node and ukf_node share the exact same fusion-config schema (odomN_config,
    imuN_config, ...) — ukf.yaml is ekf.yaml's fusion setup plus UKF-only sigma-point
    tuning (alpha/kappa/beta), so swapping filter_type is just executable + params file.
    """
    filter_type = (filter_type or 'ekf').strip().lower()
    if filter_type not in ('ekf', 'ukf'):
        print(f'[rosnav_bot] localization_filter={filter_type!r} not recognized — using ekf')
        filter_type = 'ekf'
    odom_frame = f'{namespace}/odom' if namespace else 'odom'
    params = {
        'use_sim_time': True,
        'odom_frame': odom_frame,
        'base_link_frame': f'{namespace}/base_link' if namespace else 'base_link',
        # robot_localization publishes /tf and the output Odometry's header.frame_id
        # using world_frame, not odom_frame — they must match here (no absolute/map
        # source is fused) or the published edge becomes an unnamespaced "odom" node
        # that collides across robots instead of "{ns}/odom".
        'world_frame': odom_frame,
    }
    return Node(
        package='robot_localization',
        executable=f'{filter_type}_node',
        name=f'{filter_type}_filter_node',
        namespace=namespace or None,
        parameters=[os.path.join(pkg_share, 'config', f'{filter_type}.yaml'), params],
        output='screen',
    )


def gz_bridge_yaml(lidar_type: str = '2d', enable_rgbd: bool = False,
                   enable_imu: bool = True) -> str:
    """Pick the ros_gz_bridge config for 2D/3D lidar × RGB/RGB-D.

    Every variant already bridges /imu (imu.xacro is always in the URDF), so
    enable_imu=True (default, needed by VIO such as slam_algo:=openvins) is
    satisfied by all of them; enable_imu=False is accepted for symmetry and
    returns the same file. Use bridge_has_topic() to verify a config.
    """
    is_3d = lidar_type == '3d'
    if is_3d and enable_rgbd:
        return 'gz_bridge_3d_rgbd.yaml'
    if is_3d:
        return 'gz_bridge_3d.yaml'
    if enable_rgbd:
        return 'gz_bridge_rgbd.yaml'
    return 'gz_bridge.yaml'


def bridge_has_topic(yaml_name: str, topic: str, config_dir: str = '') -> bool:
    """True if the ros_gz_bridge yaml lists `topic` as a ros_topic_name."""
    import re
    config_dir = config_dir or os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config')
    try:
        text = open(os.path.join(config_dir, yaml_name)).read()
    except OSError:
        return False
    return re.search(r'^- ros_topic_name:\s*"?%s"?\s*$' % re.escape(topic), text, re.M) is not None


def cloud_filter_node(namespace: str = '', *, voxel_size=0.10, min_range=0.3, max_range=30.0,
                      z_min=-1.0, z_max=3.0, ground_z=-99.0, min_pts=1):
    """Optional 3D-lidar preprocessing: /points -> /points_filtered (crop box, ground removal, voxel grid).

    Uses rosnav_bot's numpy pointcloud_filter.py. Heights are in the sensor frame (z=0 at the lidar).
    Only RTAB-Map's scan_cloud input is switched to /points_filtered (slam_nav.launch.py cloud_filter:=true);
    costmaps/pointcloud_to_scan keep reading /points.
    """
    ns = namespace.strip('/') if namespace else ''
    prefix = f'/{ns}' if ns else ''
    return Node(
        package='rosnav_bot', executable='pointcloud_filter.py', name='pointcloud_filter',
        namespace=ns, output='screen',
        parameters=[{
            'use_sim_time': True,
            'voxel_size': float(voxel_size), 'min_range': float(min_range), 'max_range': float(max_range),
            'z_min': float(z_min), 'z_max': float(z_max), 'ground_z': float(ground_z), 'min_pts': int(min_pts),
        }],
        remappings=[('cloud_in', f'{prefix}/points'), ('cloud_out', f'{prefix}/points_filtered')],
    )


def gz_camera_follow(entity: str, period: float = 4.0):
    """Tell the Gazebo GUI to follow `entity`. The track topic resets on every relaunch."""
    payload = (
        'track_mode: FOLLOW, '
        f'follow_target: {{name: "{entity}"}}, '
        'follow_offset: {x: -4, z: 2.5}, follow_pgain: 0.5, track_pgain: 0.5'
    )
    return TimerAction(period=period, actions=[ExecuteProcess(
        cmd=['gz', 'topic', '-t', '/gui/track', '-m', 'gz.msgs.CameraTrack', '-p', payload],
        output='screen')])


def twist_chain_node(executable: str, name: str, cmd_in: str, cmd_out: str):
    """cmd_vel filter (adas_acc.py or lane_keeping.py). Topics are absolute-or-relative names."""
    return Node(
        package='rosnav_bot', executable=executable, name=name, output='screen',
        parameters=[{'use_sim_time': True}],
        remappings=[('cmd_vel_in', cmd_in), ('cmd_vel_out', cmd_out)],
    )


def cbf_node(namespace: str, neighbors):
    """Per-robot CBF between the velocity smoother and /<ns>/cmd_vel. Off unless the launch asks."""
    return Node(
        package='rosnav_bot', executable='cbf_safety_filter.py', name='cbf_safety_filter',
        namespace=namespace, output='screen',
        parameters=[{
            'use_sim_time': True,
            'self_ns': namespace,
            'neighbors': list(neighbors),
        }],
        remappings=[
            ('cmd_vel_in', 'cmd_vel_pre_cbf'),
            ('cmd_vel_out', 'cmd_vel'),
            ('tf', '/tf'),
            ('tf_static', '/tf_static'),
        ],
    )


def door_zone_node(robots, zones_json: str):
    """One fleet node. Publishes /<ns>/door_hold and /<ns>/door_speed_limit. Off unless the launch asks."""
    return Node(
        package='rosnav_bot', executable='door_zone_manager.py', name='door_zone_manager',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robots': list(robots),
            'zones_json': zones_json,
        }],
        remappings=[('tf', '/tf'), ('tf_static', '/tf_static')],
    )


def pointcloud_to_scan_node(namespace: str = '', *, min_height=0.05, max_height=0.55,
                            range_max=30.0, ground_segment=False):
    """Project /points (3D lidar) → scan_raw so laser_filters + Nav2 keep /scan.

    Prefers ros-humble-pointcloud-to-laserscan when installed; otherwise uses
    rosnav_bot's pointcloud_to_scan.py.
    """
    remappings = [('cloud_in', 'points'), ('scan', 'scan_raw')]
    params = {
        'use_sim_time': True,
        'min_height': float(min_height),
        'max_height': float(max_height),
        'range_min': 0.30,
        'range_max': float(range_max),
        'angle_min': -3.14159,
        'angle_max': 3.14159,
        'angle_increment': 3.14159 / 180.0,
        'scan_time': 0.1,
        'use_inf': True,
    }
    if ground_segment:
        params['ground_segment'] = True
        # needs rosnav_bot's own node (pointcloud_to_laserscan has no such param)
    try:
        if ground_segment:
            raise RuntimeError('ground_segment needs rosnav_bot node')
        get_package_share_directory('pointcloud_to_laserscan')
        return Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_scan',
            namespace=namespace or None,
            output='screen',
            parameters=[params],
            remappings=remappings,
        )
    except Exception:
        return Node(
            package='rosnav_bot',
            executable='pointcloud_to_scan.py',
            name='pointcloud_to_scan',
            namespace=namespace or None,
            output='screen',
            parameters=[params],
            remappings=remappings,
        )


def spawn_robot_node(gazebo_world_name: str, topic, name, x, y, z, yaw):
    return Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', gazebo_world_name,
            '-topic', topic,
            '-name', name,
            '-x', x, '-y', y, '-z', z, '-Y', yaw,
        ],
        output='screen',
    )


def spawn_dynamic_obstacle_node(pkg_share: str, gazebo_world_name: str, name, x, y, z, yaw):
    """Spawn a models/dynamic_obstacle instance from its SDF file directly
    (no robot_description topic to spawn from, unlike spawn_robot_node)."""
    model_path = os.path.join(pkg_share, 'models', 'dynamic_obstacle', 'model.sdf')
    return Node(
        package='ros_gz_sim',
        executable='create',
        name=f'spawn_{name}',
        arguments=[
            '-world', gazebo_world_name,
            '-file', model_path,
            '-name', name,
            '-x', str(x), '-y', str(y), '-z', str(z), '-Y', str(yaw),
        ],
        output='screen',
    )


def dynamic_obstacle_bridge_node(name: str):
    """ROS -> Gazebo Twist bridge feeding the model's VelocityControl plugin."""
    return Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name=f'{name}_cmd_vel_bridge',
        arguments=[f'/model/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'],
        output='screen',
    )


def dynamic_obstacle_driver_node(name: str, axis: str, amplitude, speed):
    return Node(
        package='rosnav_bot',
        executable='dynamic_obstacle_driver.py',
        name=f'{name}_driver',
        output='screen',
        parameters=[{
            'obstacle_name': name,
            'axis': axis,
            'amplitude': float(amplitude),
            'speed': float(speed),
        }],
        remappings=[('cmd_vel', f'/model/{name}/cmd_vel')],
    )


# ──────────────────────────────────────────────────────────────────────────
# Multi-robot nav2 param namespacing
# ──────────────────────────────────────────────────────────────────────────
# nav2_multirobot_params.yaml (diff-drive) is a hand-tuned file that already
# has ROBOT_NS placeholders baked into its text. For drive types that don't
# have such a hand-tuned fleet template (mecanum, ackermann), the same
# namespacing is instead applied programmatically to the single-robot
# nav2_params_*.yaml file selected by nav2_params_filename() above — one
# source of truth per drive type, for both single- and multi-robot launches.
#
# Rule: TF frame-name values get an "<ns>/" prefix (the shared "map" frame is
# left alone, since ROS namespacing can't rewrite parameter string values —
# only topics/services/actions). Absolute topics (leading "/") referring to
# per-robot data get "/<ns>" inserted; relative topics already auto-namespace
# via the node's own ROS namespace and are left untouched.
_FRAME_KEYS = (
    ('amcl', 'base_frame_id'),
    ('amcl', 'odom_frame_id'),
    ('bt_navigator', 'robot_base_frame'),
    ('behavior_server', 'local_frame'),
    ('behavior_server', 'robot_base_frame'),
    ('collision_monitor', 'base_frame_id'),
    ('collision_monitor', 'odom_frame_id'),
)
_ABS_TOPIC_KEYS = (
    ('bt_navigator', 'odom_topic'),
)
# map_server/docking_server/loopback_simulator aren't part of the per-robot
# fleet bringup (map_server runs once, globally; loopback_simulator isn't
# used at all). docking_server IS wired for drive_type:=diff (see
# multi_robot.launch.py's docking_actions, and nav2_multirobot_params.yaml's
# docking_server: section) — but only the diff-drive template carries tuned
# dock config, so it's still stripped here for the mecanum/ackermann
# programmatic-namespacing path, which has no docking_server section at all.
_UNUSED_MULTIROBOT_NODES = ('map_server', 'docking_server', 'loopback_simulator')
# Per-robot initial pose is set dynamically (see multi_robot.launch.py); the
# single-robot file's static default would only be correct for one robot.
_STRIP_AMCL_KEYS = ('set_initial_pose', 'initial_pose_x', 'initial_pose_y', 'initial_pose_z', 'initial_pose_yaw')


def namespace_nav2_params(params: dict, ns: str) -> dict:
    """Rewrite a single-robot nav2 params dict in place for use inside a
    namespaced multi-robot fleet. Mutates and returns `params`."""
    for node, key in _FRAME_KEYS:
        section = params.get(node, {}).get('ros__parameters', {})
        if key in section and section[key] != 'map':
            section[key] = f"{ns}/{section[key]}"

    for node, key in _ABS_TOPIC_KEYS:
        section = params.get(node, {}).get('ros__parameters', {})
        if key in section and str(section[key]).startswith('/'):
            section[key] = f"/{ns}{section[key]}"

    for costmap in ('global_costmap', 'local_costmap'):
        section = params.get(costmap, {}).get(costmap, {}).get('ros__parameters', {})
        if 'robot_base_frame' in section:
            section['robot_base_frame'] = f"{ns}/{section['robot_base_frame']}"
        if costmap == 'local_costmap' and section.get('global_frame') not in (None, 'map'):
            section['global_frame'] = f"{ns}/{section['global_frame']}"
        layer = section.get('obstacle_layer', {})
        sources = str(layer.get('observation_sources', 'scan')).split()
        for src in sources:   # scan AND points/depth: a global /points would feed every robot the same cloud
            conf = layer.get(src, {})
            if isinstance(conf, dict) and str(conf.get('topic', '')).startswith('/'):
                conf['topic'] = f"/{ns}{conf['topic']}"

    amcl = params.get('amcl', {}).get('ros__parameters', {})
    for key in _STRIP_AMCL_KEYS:
        amcl.pop(key, None)

    for node in _UNUSED_MULTIROBOT_NODES:
        params.pop(node, None)

    return params


def package_available(name: str) -> bool:
    try:
        get_package_share_directory(name)
        return True
    except Exception:
        return False


def prepare_cartographer_config_dir(pkg_share: str) -> str:
    """Merge cartographer_ros lua includes with rosnav_bot's config/cartographer.

    cartographer_node only accepts one -configuration_directory, but our
    rosnav_*.lua files `include "map_builder.lua"` etc. from the upstream
    package. Copy upstream .lua files into a writable runtime dir and overlay
    our basename on top.
    """
    import shutil
    import tempfile

    our_dir = os.path.join(pkg_share, 'config', 'cartographer')
    upstream = os.path.join(
        get_package_share_directory('cartographer_ros'), 'configuration_files')
    runtime = tempfile.mkdtemp(prefix='rosnav_cartographer_')
    for name in os.listdir(upstream):
        if name.endswith('.lua'):
            shutil.copy2(os.path.join(upstream, name), os.path.join(runtime, name))
    for name in os.listdir(our_dir):
        if name.endswith('.lua'):
            shutil.copy2(os.path.join(our_dir, name), os.path.join(runtime, name))
    return runtime


def cartographer_slam_nodes(pkg_share: str, *, use_imu: bool = True,
                            resolution: float = 0.05):
    """Google Cartographer 2D SLAM + occupancy grid publisher (/map)."""
    cfg_dir = prepare_cartographer_config_dir(pkg_share)
    basename = 'rosnav_2d.lua' if use_imu else 'rosnav_2d_no_imu.lua'
    return [
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': True}],
            arguments=[
                '-configuration_directory', cfg_dir,
                '-configuration_basename', basename,
            ],
            remappings=[('scan', '/scan'), ('imu', '/imu'), ('odom', '/odom')],
        ),
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': True, 'resolution': float(resolution)}],
        ),
    ]


def rtabmap_multisensor_node(*, namespace='', lidar_type='2d', octomap=False,
                             database_path='', wait_for_transform=0.2):
    """RTAB-Map fusing RGB-D + lidar (scan or point cloud) for mapping.

    Wheel odom (fused with IMU by ekf_filter_node) remains the sole
    odom→base_link publisher. ICP registration
    uses the lidar; RGB-D adds visual loop-closure + depth occupancy.
    """
    ns = namespace.strip('/') if namespace else ''
    prefix = f'/{ns}' if ns else ''
    frame_prefix = f'{ns}/' if ns else ''
    database_path = os.path.expanduser(database_path) if database_path else ''
    use_cloud = lidar_type == '3d'

    params = {
        'use_sim_time': True,
        'frame_id': f'{frame_prefix}base_link',
        'odom_frame_id': f'{frame_prefix}odom',
        'map_frame_id': f'{frame_prefix}map',
        'subscribe_depth': True,
        'subscribe_rgb': True,
        'subscribe_scan': not use_cloud,
        'subscribe_scan_cloud': use_cloud,
        'approx_sync': True,
        'wait_for_transform': float(wait_for_transform),
        'qos_image': 1,
        'qos_camera_info': 1,
        'qos': 1,
        # scan_quality_gate publishes /scan BEST_EFFORT (2); 10 Hz scan vs 30 Hz camera
        # needs a wider approx-sync window (see rtabmap_vslam_node variant C).
        'qos_scan': 2,
        'approx_sync_max_interval': 0.1,
        'topic_queue_size': 30,
        'sync_queue_size': 30,
        'Rtabmap/TimeThr': '700',
        'Reg/Strategy': '1',       # ICP (lidar); RGB for loop-closure cues
        'Icp/PointToPlane': 'true',
        'Grid/Sensor': '2',        # both laser/cloud and depth
        'Grid/3D': 'true' if octomap else 'false',
        'Grid/CellSize': '0.05',
        'Grid/RangeMax': '12.0',
        'Grid/RayTracing': 'true',
        'Grid/NoiseFilteringRadius': '0.1',
        'Grid/NoiseFilteringMinNeighbors': '5',
        'Mem/IncrementalMemory': 'true',
    }
    if database_path:
        params['database_path'] = database_path

    remappings = [
        ('odom', f'{prefix}/odom' if ns else '/odom'),
        ('rgb/image', f'{prefix}/camera/image_raw' if ns else '/camera/image_raw'),
        ('rgb/camera_info',
         f'{prefix}/camera/camera_info' if ns else '/camera/camera_info'),
        ('depth/image',
         f'{prefix}/camera/depth/image_raw' if ns else '/camera/depth/image_raw'),
    ]
    if use_cloud:
        remappings.append(
            ('scan_cloud', f'{prefix}/points' if ns else '/points'))
    else:
        remappings.append(('scan', f'{prefix}/scan' if ns else '/scan'))
    if ns:
        remappings.extend([
            ('tf', '/tf'),
            ('tf_static', '/tf_static'),
            ('map', f'/{ns}/map'),
            ('/map', f'/{ns}/map'),
        ])

    arguments = [] if database_path else ['-d']
    kwargs = {
        'package': 'rtabmap_slam',
        'executable': 'rtabmap',
        'name': 'rtabmap',
        'output': 'screen',
        'parameters': [params],
        'remappings': remappings,
        'arguments': arguments,
    }
    if ns:
        kwargs['namespace'] = ns
    return Node(**kwargs)


_EXPLORER_ALIASES = {
    'builtin': 'builtin',
    'rosnav': 'builtin',
    'wfd': 'builtin',
    'explore_lite': 'explore_lite',
    'm-explore': 'explore_lite',
    'm_explore': 'explore_lite',
    'm-explore-ros2': 'explore_lite',
    'frontier': 'frontier_exploration_ros2',
    'frontier_exploration': 'frontier_exploration_ros2',
    'frontier_exploration_ros2': 'frontier_exploration_ros2',
    'mrtsp': 'frontier_exploration_ros2',
    'rrt': 'rrt_explore',
    'rrt_explore': 'rrt_explore',
    'rrt-explore': 'rrt_explore',
}

_EXPLORER_PACKAGES = {
    'explore_lite': 'explore_lite',
    'frontier_exploration_ros2': 'frontier_exploration_ros2',
    'rrt_explore': 'rrt_explore',
}


def resolve_explorer(explorer: str) -> str:
    """Map explorer:= aliases to a backend; fall back to builtin if the package is missing."""
    backend = _EXPLORER_ALIASES.get((explorer or 'builtin').strip().lower())
    if not backend:
        print(f'[rosnav] unknown explorer={explorer!r} — using builtin')
        return 'builtin'
    pkg = _EXPLORER_PACKAGES.get(backend)
    if pkg and not package_available(pkg):
        print(f'[rosnav] explorer={backend} requested but `{pkg}` is not built — using builtin. '
              f'Link + build: bash src/rosnav_bot/scripts/link_third_party.sh && '
              f'colcon build --symlink-install --packages-up-to {pkg}')
        return 'builtin'
    return backend


def explorer_nodes(backend, pkg_share, *, map_topic='/map', namespaces=None,
                   robot_count=1, builtin_params=None):
    """Nodes for explorer:=builtin|explore_lite|frontier_exploration_ros2|rrt."""
    namespaces = list(namespaces) if namespaces else ['']
    if backend == 'builtin':
        params = dict(builtin_params or {})
        params.setdefault('use_sim_time', True)
        if map_topic:
            params.setdefault('map_topic', map_topic)
        return [Node(
            package='rosnav_bot',
            executable='frontier_explorer.py',
            name='frontier_explorer',
            output='screen',
            parameters=[params],
        )]

    if backend == 'rrt_explore':
        ns0 = namespaces[0] if namespaces and namespaces[0] else ''
        costmap = f'/{ns0}/global_costmap/costmap' if ns0 else '/global_costmap/costmap'
        # rrt_explore's C++ node parses a robot ID out of its own ROS
        # namespace assuming a "robotN" prefix (get_ros_parameters(),
        # rrt.cpp:517) — with no namespace at all (single-robot mode) that
        # parse throws, get_ros_parameters() returns false, and the
        # constructor bails before setting up any subscriptions/timers
        # (rrt.cpp:45): the node stays alive but never explores. Every param
        # below is already absolute-pathed (map_topic/costmap_topic start
        # with '/', robot_base_frame is a TF frame name, not a topic), so
        # giving it a synthetic "robot1" namespace just satisfies that parse
        # without remapping anything else.
        rrt_namespace = ns0 or 'robot1'
        # rrt.cpp used to hardcode its NavigateToPose action client to the
        # plain name "navigate_to_pose", so ROS2 resolved it relative to the
        # node's own namespace — "/robot1/navigate_to_pose" here. That's
        # correct in real multi-robot mode (ns0 set, each robot's own
        # namespaced bt_navigator actually serves that action there). But
        # when ns0 is empty (single-robot; 'robot1' above is purely synthetic
        # to satisfy rrt.cpp's namespace parse), bt_navigator itself is NOT
        # namespaced — it only serves the global "/navigate_to_pose" — so
        # rrt's action client silently talked to a server that doesn't exist
        # and async_send_goal() never completed (confirmed live 2026-08-26:
        # "Goal: x, y" logs, then nothing — no goal ever reaches
        # bt_navigator/controller_server, no motion).
        #
        # A launch-level `remappings=[('navigate_to_pose', '/navigate_to_pose')]`
        # was tried first and does NOT work for this action name — confirmed
        # live: `ros2 action info` still showed this node as a client of the
        # namespaced action even with that remap applied via the process's
        # own `-r navigate_to_pose:=/navigate_to_pose` CLI arg. Fixed
        # properly instead by patching rrt.cpp (vendored at
        # ~/rosnav_sources/rrt-explore, not apt-installed) to read the
        # action name from a new `nav_to_pose_action_name` parameter instead
        # of a hardcoded string, and passing the real absolute name here.
        nav_to_pose_action_name = ns0 and f'/{ns0}/navigate_to_pose' or '/navigate_to_pose'
        return [Node(
            package='rrt_explore',
            executable='rrt',
            name='rrt',
            namespace=rrt_namespace,
            output='screen',
            parameters=[os.path.join(pkg_share, 'config', 'rrt_explore.yaml'), {
                'use_sim_time': True,
                'map_topic': map_topic,
                'costmap_topic': costmap,
                'robot_base_frame': 'base_link',
                'robot_frame_prefix': 'robot',
                'robot_count': int(robot_count),
                'nav_to_pose_action_name': nav_to_pose_action_name,
            }],
        )]

    nodes = []
    for ns in namespaces:
        prefix = f'/{ns}' if ns else ''
        base_frame = f'{ns}/base_link' if ns else 'base_link'
        if backend == 'explore_lite':
            nodes.append(Node(
                package='explore_lite',
                executable='explore',
                name='explore_node',
                namespace=ns,
                output='screen',
                # explore_lite exits for good on "All frontiers traversed/tried out"; restart it
                # (fresh blacklist) so a later, bigger map gets explored.
                respawn=True,
                respawn_delay=15.0,
                parameters=[os.path.join(pkg_share, 'config', 'explore_lite.yaml'), {
                    'use_sim_time': True,
                    'robot_base_frame': base_frame,
                    'costmap_topic': map_topic,
                }],
                remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')] if ns else [],
            ))
        elif backend == 'frontier_exploration_ros2':
            nodes.append(Node(
                package='frontier_exploration_ros2',
                executable='frontier_explorer',
                name='frontier_explorer',
                namespace=ns,
                output='screen',
                parameters=[os.path.join(pkg_share, 'config', 'frontier_exploration.yaml'), {
                    'use_sim_time': True,
                    'map_topic': map_topic,
                    'costmap_topic': f'{prefix}/global_costmap/costmap' if ns else '/global_costmap/costmap',
                    'local_costmap_topic': f'{prefix}/local_costmap/costmap' if ns else '/local_costmap/costmap',
                    'robot_base_frame': base_frame,
                    'navigate_to_pose_action_name': 'navigate_to_pose',
                    'autostart': True,
                }],
            ))
    return nodes


def cslam_lidar_nodes(pkg_share, *, robot_id=0, max_nb_robots=1, namespace=''):
    """Swarm-SLAM (C-SLAM) lidar frontend + pose-graph backend."""
    cfg = os.path.join(pkg_share, 'config', 'cslam_lidar.yaml')
    extra = {
        'robot_id': int(robot_id),
        'max_nb_robots': int(max_nb_robots),
        'use_sim_time': True,
    }
    return [
        Node(
            package='cslam',
            executable='loop_closure_detection_node.py',
            name='cslam_loop_closure_detection',
            namespace=namespace,
            output='screen',
            parameters=[cfg, extra]),
        Node(
            package='cslam',
            executable='lidar_handler_node.py',
            name='cslam_map_manager',
            namespace=namespace,
            output='screen',
            parameters=[cfg, extra]),
        Node(
            package='cslam',
            executable='pose_graph_manager',
            name='cslam_pose_graph_manager',
            namespace=namespace,
            output='screen',
            parameters=[cfg, extra]),
    ]


def multi_robot_rgbd_bridge_args(namespace: str):
    """Return (bridge_arguments, remappings) for one namespaced RGB-D camera."""
    ns = namespace.strip('/')
    arguments = [
        f'/{ns}/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
        f'/{ns}/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
        f'/{ns}/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        f'/{ns}/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
    ]
    remappings = [
        (f'/{ns}/camera/image', f'/{ns}/camera/image_raw'),
        (f'/{ns}/camera/depth_image', f'/{ns}/camera/depth/image_raw'),
        (f'/{ns}/camera/points', f'/{ns}/camera/depth/points'),
    ]
    return arguments, remappings


# RTAB-Map Vis/FeatureType enum
_RTAB_FEATURES = {'surf': 0, 'sift': 1, 'orb': 2, 'fast_freak': 3, 'fast_brief': 4,
                  'gftt_freak': 5, 'gftt_brief': 6, 'gftt_orb': 7, 'superpoint': 8}


def resolve_vslam_variant(arg, scan_source='lidar'):
    """'auto' (default) -> 'S' with the depth-camera scan, else 'H'. Any explicit letter is kept.

    Measured 2026-12-25 (cafe, scan_source:=camera, 3 valid runs each, real truth map): S wall F1 34.2 vs 22.3,
    false-free walls 4.2 vs 23.9 %, map->odom jumps 1 vs 5 per run, so S is the camera default.
    """
    v = (arg or 'auto').strip()
    if v.lower() == 'auto':
        return 'S' if scan_source == 'camera' else 'H'
    return v


def parse_rtab_extra_params(text):
    """Parse 'Key=Value;Key2=Value2' into an ordered dict of strings (last duplicate wins).

    Empty/blank text -> {}. Malformed entries raise ValueError. Stray empty
    segments (trailing ';') are ignored.
    """
    out = {}
    if not text or not text.strip():
        return out
    for raw in text.split(';'):
        entry = raw.strip()
        if not entry:
            continue
        key, sep, val = entry.partition('=')
        key, val = key.strip(), val.strip()
        if not sep or not key or not val:
            raise ValueError(f"RTAB_EXTRA_PARAMS entry {entry!r} is malformed; expected Key=Value "
                             f"(e.g. 'Vis/MinInliers=30;Rtabmap/LoopThr=0.15')")
        out.pop(key, None)  # duplicate: last wins, and it moves to the end
        out[key] = val
    return out


def apply_rtab_extra_params(params, text):
    """Override params in place from RTAB_EXTRA_PARAMS-style text; returns the applied dict."""
    extra = parse_rtab_extra_params(text)
    for k, v in extra.items():
        print(f'[rtabmap_vslam_node] RTAB_EXTRA_PARAMS override {k}: {params.get(k, "<unset>")!r} -> {v!r}')
        params[k] = v
    return extra


def rtabmap_vslam_node(*, namespace='', localization=False, database_path='',
                       wait_for_transform=0.2, octomap=False, publish_tf=True,
                       variant='A', features='default'):
    """RTAB-Map RGB-D visual SLAM / localization (slam_algo:=vslam).

    Uses wheel odom TF (no visual odometry node) so ekf_filter_node (fusing
    wheel odom + IMU) remains the sole odom→base_link publisher — same
    pattern as slam_algo:=3d.
    Occupancy grid comes from the depth camera (Grid/Sensor=1).
    """
    ns = namespace.strip('/') if namespace else ''
    prefix = f'/{ns}' if ns else ''
    frame_prefix = f'{ns}/' if ns else ''
    database_path = os.path.expanduser(database_path) if database_path else ''
    variant = (variant or 'A').strip().upper()

    if localization and not database_path:
        raise ValueError('rtabmap_vslam localization requires database_path')

    params = {
        'use_sim_time': True,
        'frame_id': f'{frame_prefix}base_link',
        'odom_frame_id': f'{frame_prefix}odom',
        'map_frame_id': f'{frame_prefix}map',
        'subscribe_depth': True,
        'subscribe_rgb': True,
        'subscribe_scan_cloud': False,
        'approx_sync': True,
        'wait_for_transform': float(wait_for_transform),
        # ros_gz_bridge publishes camera topics RELIABLE; RTAB defaults to
        # BEST_EFFORT and never matches — force Reliable (1).
        'qos_image': 1,
        'qos_camera_info': 1,
        'qos': 1,
        # Without a time budget, RTAB-Map's per-cycle cost grows unbounded as
        # working memory grows (observed: 0.04s -> 2.2s over ~45 nodes),
        # falling behind real time and smearing the map->odom correction.
        # Without this RTAB-Map republishes /map only when it adds a node, i.e. only when the robot moves; the
        # frontier explorer needs map updates to pick goals, so a stationary robot deadlocks (maze: map_msgs=1
        # for 25 min, 0 goals). Keep updating the map while stationary.
        'map_always_update': True,
        'Rtabmap/TimeThr': '700',
        'Reg/Strategy': '0',       # visual (RGB-D) registration
        'Grid/Sensor': '1',        # occupancy from depth camera
        'Grid/3D': 'true' if octomap else 'false',
        'Grid/CellSize': '0.05',
        'Grid/RangeMax': '8.0',
        'Grid/RayTracing': 'true',
        # False = pose-only (visual_reloc alongside AMCL): AMCL stays the map->odom owner.
        'publish_tf': bool(publish_tf),
        # map->odom publish period (s). 0.05 = 20 Hz default; RTAB_TF_DELAY env lets benchmarks test a slower rate
        'tf_delay': float(os.environ.get('RTAB_TF_DELAY', '0.05')),
        # Odometry comes from TF (EKF of wheel odom + IMU), so RTAB-Map has no covariance for it and assumes
        # variance 0.001 (std 3 cm). Wheel slip is bigger than that, and the graph check (RGBD/OptimizeMaxError=3 std)
        # then rejects loop closures that are only ~10 cm off (seen: ratio 3.09, 14 rejections in one run).
        # RTAB_ODOM_VAR env overrides it for A/B runs; the default is the RTAB-Map default until a run shows better.
        'odom_tf_linear_variance': float(os.environ.get('RTAB_ODOM_VAR', '0.001')),
        'odom_tf_angular_variance': float(os.environ.get('RTAB_ODOM_VAR', '0.001')),
        'Mem/IncrementalMemory': 'false' if localization else 'true',
        'Mem/InitWMWithAllNodes': 'true' if localization else 'false',
    }
    # Tuning variants (benchmark_vslam_variants.sh compares them):
    #   A  baseline RGB-D (depth-camera grid)
    #   B  A + planar-robot constraint (no z/pitch/roll drift warping the map)
    #      + denser node creation / faster detection so the grid grows while moving
    #   C  B + lidar scan grid and visual+ICP registration (what the 3d/multisensor
    #      modes do) — fixes the tiny narrow-FOV depth-only map
    if variant in ('B', 'C'):
        params.update({
            'Reg/Force3DoF': 'true',
            'Optimizer/Slam2D': 'true',
            'Rtabmap/DetectionRate': '2',
            'RGBD/LinearUpdate': '0.05',
            'RGBD/AngularUpdate': '0.05',
        })
    # E/F: B + fixes for the depth-grid scribble near walls (camera is pitched 5 deg down, so
    # the default normals segmentation reads far floor as obstacle; depth noise grows with range)
    #   E  B + denoise (speckle/cluster filters) + shorter range, keep normals segmentation
    #   F  E + rtabmap_demos height-filter recipe (no normals segmentation)
    if variant in ('E', 'F', 'H', 'S'):
        params.update({
            'Reg/Force3DoF': 'true',
            'Optimizer/Slam2D': 'true',
            'Rtabmap/DetectionRate': '2',
            'RGBD/LinearUpdate': '0.05',
            'RGBD/AngularUpdate': '0.05',
            'Grid/RangeMax': '4.0',
            'Grid/NoiseFilteringRadius': '0.1',
            'Grid/NoiseFilteringMinNeighbors': '4',
            'Grid/MinClusterSize': '20',
        })
    if variant in ('F', 'H', 'S'):
        params.update({
            'Grid/NormalsSegmentation': 'false',
            'Grid/MaxGroundHeight': '0.08',
            'Grid/MaxObstacleHeight': '1.0',
        })
    if variant in ('H', 'S'):   # F with longer range + looser cluster filter (F mapped only half the cafe)
        params.update({
            'Grid/RangeMax': '6.0',
            'Grid/NoiseFilteringMinNeighbors': '3',
            'Grid/MinClusterSize': '10',
            # A false loop closure (distant look-alike cafe nodes) used to shift map->odom by ~4.5 m. With wheel odom
            # this good, any closure that moves the map >1 m is wrong. Clean 5 min cafe runs, camera scan: default 10 and
            # 12 map jumps, fixed 0 and 0. Lidar scan (H): 12 jumps, wall F1 18.5 -> 0 jumps, 31.7 (one run).
            'RGBD/MaxLoopClosureDistance': '1.0',
            'Optimizer/Robust': 'true',
        })
    if variant == 'S':
        # H's visual registration and filters, but the OCCUPANCY GRID comes from /scan instead of the depth cloud.
        # With scan_source:=camera that scan is scripts/depth_to_scan.py (floor-aware, nearest obstacle per bearing),
        # which avoids the depth-grid streaks along walls. No ICP: a 90 deg scan is too short to register with.
        params.update({
            'subscribe_scan': True,
            'qos_scan': 2,                       # scan_quality_gate publishes /scan BEST_EFFORT
            'approx_sync_max_interval': 0.1,
            'topic_queue_size': 30,
            'sync_queue_size': 30,
            'Grid/Sensor': '0',
            'Grid/RangeMax': '6.0',
        })
    if variant == 'C':
        params.update({
            'subscribe_scan': True,
            # scan_quality_gate publishes /scan BEST_EFFORT; RTAB-Map defaults to RELIABLE and
            # silently receives nothing -> force best-effort (2).
            'qos_scan': 2,
            # 10 Hz scan vs 30 Hz camera never lined up under the default 10 ms
            # approx-sync window ("Did not receive data since 5 seconds").
            'approx_sync_max_interval': 0.1,
            'topic_queue_size': 30,
            'sync_queue_size': 30,
            'Reg/Strategy': '2',        # visual + ICP refinement
            'Grid/Sensor': '0',         # occupancy from the 2D lidar
            'Grid/RangeMax': '12.0',
            'Icp/VoxelSize': '0.05',
            'Icp/MaxCorrespondenceDistance': '0.2',
        })
    feat = (features or 'default').strip().lower()
    if feat != 'default':
        if feat not in _RTAB_FEATURES:
            raise ValueError(f"vslam_features:={feat} unknown; choose from {sorted(_RTAB_FEATURES)}")
        params['Vis/FeatureType'] = str(_RTAB_FEATURES[feat])
        params['Vis/MaxFeatures'] = '1000'
    print(f'[rtabmap_vslam_node] features={feat} variant={variant} Reg/Strategy={params["Reg/Strategy"]} '
          f'Grid/Sensor={params["Grid/Sensor"]} Force3DoF={params.get("Reg/Force3DoF", "false")}')
    if database_path:
        params['database_path'] = database_path
    apply_rtab_extra_params(params, os.environ.get('RTAB_EXTRA_PARAMS', ''))

    remappings = [
        ('odom', f'{prefix}/odom' if ns else '/odom'),
        ('rgb/image', f'{prefix}/camera/image_raw' if ns else '/camera/image_raw'),
        ('rgb/camera_info',
         f'{prefix}/camera/camera_info' if ns else '/camera/camera_info'),
        ('depth/image',
         f'{prefix}/camera/depth/image_raw' if ns else '/camera/depth/image_raw'),
        ('scan', f'{prefix}/scan' if ns else '/scan'),
    ]
    if ns:
        remappings.extend([
            ('tf', '/tf'),
            ('tf_static', '/tf_static'),
            ('map', f'/{ns}/map'),
            ('/map', f'/{ns}/map'),
        ])
    elif not publish_tf:
        # Pose-only mode runs next to map_server — keep RTAB-Map's grid off /map.
        remappings.extend([('map', '/rtabmap/map'), ('/map', '/rtabmap/map')])

    # Fresh DB each mapping run when no persist path; otherwise open/create
    # database_path. Localization never uses -d (would wipe the map).
    if localization or database_path:
        arguments = []
    else:
        arguments = ['-d']

    kwargs = {
        'package': 'rtabmap_slam',
        'executable': 'rtabmap',
        'name': 'rtabmap',
        'output': 'screen',
        'parameters': [params],
        'remappings': remappings,
        'arguments': arguments,
    }
    if ns:
        kwargs['namespace'] = ns
    return Node(**kwargs)


def parse_param_overrides(raw: str) -> dict:
    """Parse a JSON object of node-parameter overrides ('' -> {}). Raises on bad JSON
    so a typo'd ablation fails loudly instead of silently running the baseline."""
    import json
    raw = (raw or '').strip()
    if not raw:
        return {}
    data = json.loads(raw)
    if not isinstance(data, dict):
        raise ValueError(f'explorer_params must be a JSON object, got {type(data).__name__}')
    return data


# ── RViz config for N robots ─────────────────────────────────────────────────
_FLEET_COLORS = ['255; 85; 0', '0; 170; 255', '85; 255; 0', '255; 0; 200', '255; 220; 0',
                 '0; 255; 200', '170; 85; 255', '255; 255; 255']


def _find_display(displays, name):
    """First display called `name`, searching nested rviz_common/Group displays too."""
    for d in displays:
        if d.get('Name') == name:
            return d, displays
        if 'Displays' in d:
            hit = _find_display(d['Displays'], name)
            if hit:
                return hit
    return None


def occupancy_cloud_node(map_topic='/map'):
    """Converter that feeds fleet_rviz_config(map_display='cloud'): /map -> /map_viz/{occupied,free} clouds."""
    return Node(package='rosnav_bot', executable='occupancy_cloud.py', name='occupancy_cloud',
                output='screen', parameters=[{'use_sim_time': True, 'map_topic': map_topic}])


def _cloud_display(name, topic, color, alpha, size):
    return {'Class': 'rviz_default_plugins/PointCloud2', 'Name': name, 'Enabled': True,
            'Topic': {'Value': topic, 'Depth': 1, 'Durability Policy': 'Transient Local',
                      'Reliability Policy': 'Reliable', 'History Policy': 'Keep Last', 'Filter size': 10},
            'Color Transformer': 'FlatColor', 'Position Transformer': 'XYZ', 'Color': color,
            'Style': 'Flat Squares', 'Size (m)': size, 'Alpha': alpha, 'Decay Time': 0.0,
            'Use Fixed Frame': True, 'Selectable': False, 'Value': True}


def fleet_rviz_config(names, base_path, view_scale=38.0, map_display='cloud', map_resolution=0.05):
    """RViz config dict for any number of robots: starts from multi_robot.rviz (map, TF, grid),
    clones the Robot1 model per name and adds a coloured /<name>/plan Path + /<name>/scan each.

    map_display (RViz shader workaround, 2026-11-20): RViz2 Humble's Map display draws all three Color
    Schemes (map/costmap/raw) via the same GLSL program rviz/glsl120/indexed_8bit_image, which fails to
    link on some Mesa drivers. 'cloud' (default) swaps the primary "Map" display for two PointCloud2
    displays fed by scripts/occupancy_cloud.py (/map_viz/occupied + /map_viz/free) -- the launch must run
    `occupancy_cloud_node()`. 'map' keeps the original Map display unchanged (no converter needed).
    Costmap displays are left as Map displays either way."""
    import copy
    import yaml
    if map_display not in ('cloud', 'map'):
        raise ValueError(f"map_display must be 'cloud' or 'map', got {map_display!r}")
    with open(base_path) as f:
        cfg = yaml.safe_load(f)
    disp = cfg['Visualization Manager']['Displays']
    group = next(d for d in disp if d.get('Name') == 'Robot & TF')
    model = next(d for d in group['Displays'] if d.get('Name') == 'Robot1 Model')
    group['Displays'] = [d for d in group['Displays'] if not str(d.get('Name', '')).endswith(' Model')]
    disp[:] = [d for d in disp if d.get('Name') != 'Sensors']  # per-robot scans added below
    for i, ns in enumerate(names):
        col = _FLEET_COLORS[i % len(_FLEET_COLORS)]
        m = copy.deepcopy(model)
        m['Name'] = f'{ns} Model'
        m['TF Prefix'] = ns
        m['Description Topic']['Value'] = f'/{ns}/robot_description'
        group['Displays'].append(m)
        disp.append({'Class': 'rviz_default_plugins/Path', 'Name': f'{ns} plan', 'Enabled': True,
                     'Topic': {'Value': f'/{ns}/plan', 'Depth': 5, 'Reliability Policy': 'Reliable'},
                     'Color': col, 'Line Style': 'Lines', 'Line Width': 0.04, 'Alpha': 0.9})
        disp.append({'Class': 'rviz_default_plugins/LaserScan', 'Name': f'{ns} scan', 'Enabled': True,
                     'Topic': {'Value': f'/{ns}/scan', 'Depth': 5, 'Reliability Policy': 'Best Effort'},
                     'Color Transformer': 'FlatColor', 'Color': col, 'Size (m)': 0.03,
                     'Style': 'Points', 'Alpha': 0.6})
    if map_display == 'cloud':
        hit = _find_display(disp, 'Map')
        if hit and hit[0].get('Class') == 'rviz_default_plugins/Map':
            siblings = hit[1]
            idx = siblings.index(hit[0])
            siblings[idx:idx + 1] = [
                _cloud_display('Map free', '/map_viz/free', '225; 225; 225', 0.7, map_resolution),
                _cloud_display('Map occupied', '/map_viz/occupied', '20; 20; 20', 1.0, map_resolution)]
    views = cfg['Visualization Manager'].get('Views', {})
    views['Current'] = {'Class': 'rviz_default_plugins/TopDownOrtho', 'Name': 'Current View',
                        'Scale': view_scale, 'X': 0.0, 'Y': 0.0, 'Angle': 0.0,
                        'Near Clip Distance': 0.01, 'Far Clip Distance': 100.0, 'Invert Z Axis': False,
                        'Value': 'TopDownOrtho (rviz_default_plugins)'}
    cfg['Visualization Manager']['Views'] = views
    return cfg


def default_map_save_prefix(world_name: str) -> str:
    """Where explore runs auto-save maps. Outside the package maps/ dir (symlinked into the repo by
    --symlink-install) so a run can never overwrite a committed, ready-made map."""
    out_dir = os.path.expanduser('~/.ros/rosnav_maps')
    os.makedirs(out_dir, exist_ok=True)
    return os.path.join(out_dir, f'map_{world_name}')
