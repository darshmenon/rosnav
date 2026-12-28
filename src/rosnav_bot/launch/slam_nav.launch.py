"""
slam_nav.launch.py
==================
One-shot launch: Gazebo + Robot + Nav2 + RViz.

SLAM mode (default):
  ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital explore:=true

RGB-D visual SLAM (RTAB-Map, textured worlds recommended):
  ros2 launch rosnav_bot slam_nav.launch.py world_name:=cafe \\
    slam_algo:=vslam rtabmap_db:=src/rosnav_bot/maps/rtabmap_cafe.db

VSLAM localization + Nav2 (no AMCL; loads the RTAB .db):
  ros2 launch rosnav_bot slam_nav.launch.py world_name:=cafe \\
    slam:=false slam_algo:=vslam rtabmap_db:=src/rosnav_bot/maps/rtabmap_cafe.db

Nav-on-map mode (pre-built OccupancyGrid, AMCL localization):
  ros2 launch rosnav_bot slam_nav.launch.py world_name:=hospital slam:=false

When slam:=false and slam_algo is not vslam, the launch uses
map_<world_name>.yaml from the maps/ directory with AMCL.

ORB-SLAM3 (feature-based VSLAM, separate sidecar container — see
docker/orb_slam3/README.md for why it can't run in-process here):
  ros2 launch rosnav_bot slam_nav.launch.py slam_algo:=orbslam3 world_name:=cafe explore:=true
  docker compose up orb_slam3    # run alongside, in another terminal
"""

import os
import sys
import tempfile
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _common  # noqa: E402  (shared with multi_robot.launch.py)

ROS_DISTRO = _common.ROS_DISTRO


def _resolve_world_name(raw_name: str, world_path: str) -> str:
    if raw_name:
        return os.path.splitext(os.path.basename(raw_name))[0]
    return os.path.splitext(os.path.basename(world_path))[0]


def _resolve_world_path(world_name_arg: str, world_arg: str, pkg_share: str) -> str:
    world_arg = world_arg.strip()
    if world_arg:
        return os.path.expanduser(world_arg)
    world_name = os.path.splitext(os.path.basename(world_name_arg.strip() or 'cafe'))[0]
    return os.path.join(pkg_share, 'worlds', f'{world_name}.world')


def _resolve_map_prefix(map_prefix_arg: str, world_name: str, pkg_share: str) -> str:
    if map_prefix_arg:
        return os.path.expanduser(map_prefix_arg)
    return _common.default_map_save_prefix(world_name)


def _resolve_map_yaml(world_name: str, pkg_share: str) -> str:
    candidates = [
        os.path.join(pkg_share, 'maps', f'map_{world_name}.yaml'),
        os.path.join(pkg_share, 'maps', f'{world_name}_map.yaml'),
    ]
    for c in candidates:
        if os.path.exists(c):
            return c
    return candidates[0]


def _resolve_slam_params_file(raw_value: str, pkg_share: str) -> str:
    """Resolve an optional slam_toolbox params override."""
    value = raw_value.strip()
    if not value:
        return ''
    if os.path.isabs(value) or os.path.sep in value:
        return os.path.expanduser(value)
    if not value.endswith(('.yaml', '.yml')):
        value = f'{value}.yaml'
    return os.path.join(pkg_share, 'config', value)


# Per-world spawn points verified live to avoid known SLAM failure modes at
# the generic default (1.5, 1.0): 'outdoor's flat bowl-center default is out
# of lidar range of any terrain (map stays 0x0 forever); 'multi_terrain's
# open flat pad gives RTAB-Map's ICP nothing to lock onto, so drift shows up
# as false obstacles that box the robot in near spawn; 'tugbot_warehouse's
# old (0, 12, yaw=3.14) default faced the lidar into the loading-dock's open
# floor — 64.7% of beams permanently exceeded scan_quality_gate's 50%
# max_nan_ratio (confirmed live 2026-09-10: 45s/1000 scans, 0 ever accepted,
# zero odom motion — nothing ever primes SLAM's first scan, so the robot
# never gets a reason to move and self-correct). Only applied when the
# corresponding spawn_* argument is left at its 'auto' sentinel, so an
# explicit spawn_x/y/z/yaw override always wins.
_WORLD_SPAWN_DEFAULTS = {
    'outdoor': {'x': '40.0', 'y': '0.0', 'z': '8.4', 'yaw': '0.0'},
    'outdoor_arena': {'x': '40.0', 'y': '0.0', 'z': '8.4', 'yaw': '0.0'},
    'outdoor_rocks': {'x': '40.0', 'y': '0.0', 'z': '8.4', 'yaw': '0.0'},
    'multi_terrain': {'x': '0.0', 'y': '0.0', 'z': '0.3', 'yaw': '0.0'},
    # Three drive-over hills (scripts/gen_ramp_world.py); start flat west of the hills, facing them
    'ramp_park': {'x': '-5.0', 'y': '0.0', 'z': '0.3', 'yaw': '0.0'},
    # Generated all-rough heightmap world (scripts/gen_rough_terrain.py); pad height 0.88 + 0.3 clearance
    'rough_terrain': {'x': '0.0', 'y': '0.0', 'z': '1.18', 'yaw': '0.0'},
    # Open aisle near west wall of OpenRobotics Depot (~30×15 m)
    'warehouse_depot': {'x': '-11.0', 'y': '0.0', 'z': '0.3', 'yaw': '0.0'},
    # Living-room floor of Lake House (interior ~z=6.90)
    'lake_house': {'x': '1.2', 'y': '0.8', 'z': '7.2', 'yaw': '0.0'},
    # Center aisle of AWS RoboMaker warehouse (away from clutter at y>2)
    'aws_warehouse': {'x': '0.5', 'y': '0.0', 'z': '0.3', 'yaw': '0.0'},
    # Inside the shelf grid (rows at x=-4.4/x=5.6, cross-aisles at
    # y=-0.69/2.31/5.31/8.34) instead of the old loading-dock spot — see
    # comment above. Verified live: 58.9% valid scans, SLAM locks on
    # immediately.
    'tugbot_warehouse': {'x': '0.5', 'y': '1.5', 'z': '0.3', 'yaw': '0.0'},
    # Cafe interior, looking down the seating aisle
    'cafe': {'x': '0.0', 'y': '-2.0', 'z': '0.3', 'yaw': '-1.57'},
    # Living room floor, clear of sofa/coffee-table/TV-stand and both hallway
    # walls (house.world's generic-default spawn wedged the robot against
    # the 1.2m-wide hallway wall near the bathroom doorway).
    'house': {'x': '-2.5', 'y': '3.0', 'z': '0.3', 'yaw': '0.0'},
    'house_nolive': {'x': '-2.5', 'y': '3.0', 'z': '0.3', 'yaw': '0.0'},   # house.world minus staircase and living-room furniture
    'house_nostair': {'x': '-2.5', 'y': '3.0', 'z': '0.3', 'yaw': '0.0'},   # house.world minus the staircase blocking the living-room doorway
    'house_clear': {'x': '-2.5', 'y': '3.0', 'z': '0.3', 'yaw': '0.0'},   # house.world without furniture
    # Corridor west end — matches office.world's documented spawn zone
    # (x=-9..-3, y=-0.5..+0.5); generic default landed the robot ~0.2m from
    # the north corridor wall (ncw_3).
    'office': {'x': '-6.0', 'y': '0.0', 'z': '0.3', 'yaw': '0.0'},
    # Staging zone — matches warehouse.world's documented spawn area
    # (x=-9..-5, y=-6..6); generic default landed the robot inside shelf
    # sh_3f_1's collision box (x=-1.4..1.4, y=0.75..1.25).
    'warehouse': {'x': '-7.0', 'y': '0.0', 'z': '0.3', 'yaw': '0.0'},
    # Clear center hallway of simple_rooms.world. The layout intentionally
    # gives 2m doorways and a 3m hall for low-friction exploration tests.
    'simple_rooms': {'x': '0.0', 'y': '0.0', 'z': '0.3', 'yaw': '0.0'},
    # Off-center spawn in an asymmetric near-100% coverage sanity target
    # (11m x 9m interior).
    'coverage_100': {'x': '-1.6', 'y': '-0.8', 'z': '0.3', 'yaw': '0.3'},
    # West staging zone of the terrain/drive-base differentiation world.
    'multi_terrain_robot_diff': {'x': '-9.2', 'y': '0.0', 'z': '0.3', 'yaw': '0.0'},
    # South-central floor of bench_room_cluttered's spawn-side half — clear
    # of the divider wall and every crate by >=0.8m. The generic default
    # (1.5, 1.0) sits ~0.46m from cb_box_3, inside the collision monitor's
    # 0.55m stop radius, latching STOP before the robot ever moves.
    'bench_room_cluttered': {'x': '-0.6', 'y': '-1.6', 'z': '0.3', 'yaw': '0.0'},
    # Open floor between the south aisle (y=-5.2) and the center aisle (y=0),
    # clear of the bench and the west tables. People are driven separately
    # by moving_obstacles_gz.py --world crowd.
    'crowd': {'x': '-5.5', 'y': '-2.0', 'z': '0.3', 'yaw': '0.0'},
}
_GENERIC_SPAWN_DEFAULT = {'x': '1.5', 'y': '1.0', 'z': '0.3', 'yaw': '0.0'}


def _resolve_spawn(world_name: str, x_arg: str, y_arg: str, z_arg: str, yaw_arg: str):
    defaults = _WORLD_SPAWN_DEFAULTS.get(world_name, _GENERIC_SPAWN_DEFAULT)
    return (
        defaults['x'] if x_arg == 'auto' else x_arg,
        defaults['y'] if y_arg == 'auto' else y_arg,
        defaults['z'] if z_arg == 'auto' else z_arg,
        defaults['yaw'] if yaw_arg == 'auto' else yaw_arg,
    )


def _apply_terrain_cost(context, pkg_share: str, drive_type: str) -> str:
    """terrain_cost:=<ply> -> build layered speed/keepout masks and fill the gs_*_mask args left empty."""
    ply = LaunchConfiguration('terrain_cost').perform(context).strip()
    if not ply:
        return '[slam_nav] terrain_cost disabled (not set).'
    if not os.path.isfile(ply):
        raise RuntimeError(f'[slam_nav] terrain_cost: no such file: {ply}')
    # next to this launch file's package: installed in lib/<pkg>, or scripts/ in a source tree
    script = os.path.join(pkg_share, '..', '..', 'lib', 'rosnav_bot', 'ply_to_layered_costmap.py')
    if not os.path.isfile(script):
        script = os.path.join(pkg_share, 'scripts', 'ply_to_layered_costmap.py')
    out = os.path.join(tempfile.mkdtemp(prefix='terrain_cost_'), 'terrain')
    result = subprocess.run(
        [sys.executable, script, '--ply', ply, '--out', out, '--drive-type', drive_type],
        capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError(f'[slam_nav] terrain_cost failed:\n{result.stderr[-2000:]}')
    used = []
    for arg, suffix in (('gs_speed_mask', '_speed.yaml'), ('gs_keepout_mask', '_keepout.yaml')):
        if not LaunchConfiguration(arg).perform(context).strip():
            context.launch_configurations[arg] = out + suffix
            used.append(arg)
    return (f'[slam_nav] terrain_cost: {ply} -> {out}_*; set {used or "nothing (masks given explicitly)"} '
            f'(PLY must be in the map frame). {result.stdout.strip()}')


def _build_runtime_actions(context, pkg_share: str):
    world_name_arg = LaunchConfiguration('world_name').perform(context)
    world_arg = LaunchConfiguration('world').perform(context)
    rviz = LaunchConfiguration('rviz')
    headless = LaunchConfiguration('headless')
    explore = LaunchConfiguration('explore')
    slam_arg = LaunchConfiguration('slam').perform(context).lower()
    use_slam = slam_arg in ('true', '1', 'yes')
    robot_name = LaunchConfiguration('robot_name')
    controller = LaunchConfiguration('controller').perform(context).strip().lower()
    drive_type = LaunchConfiguration('drive_type').perform(context).strip().lower()
    terrain_log = _apply_terrain_cost(context, pkg_share, drive_type)
    robot_model = LaunchConfiguration('robot_model').perform(context).strip().lower()
    lidar_type = LaunchConfiguration('lidar_type').perform(context).strip().lower()
    if lidar_type == '3d' and drive_type != 'diff':
        print(f'[slam_nav] lidar_type=3d only supported for drive_type:=diff '
              f'(got drive_type:={drive_type}) — falling back to 2d')
        lidar_type = '2d'
    lidar3d_height = LaunchConfiguration('lidar3d_height').perform(context).strip()
    lidar3d_vfov_deg = LaunchConfiguration('lidar3d_vfov_deg').perform(context).strip()
    octomap = _common.truthy(LaunchConfiguration('octomap').perform(context))
    slam_debug_enabled = _common.truthy(
        LaunchConfiguration('slam_debug').perform(context))

    slam_algo = LaunchConfiguration('slam_algo').perform(context).strip().lower()
    # Defined early (not just inside the use_slam branch below) so the summary
    # LogInfo at the bottom of this function can always reference it.
    slam_toolbox_mode = LaunchConfiguration('slam_toolbox_mode').perform(context).strip().lower() if slam_algo == '2d' else 'n/a'
    slam_params_file_override = _resolve_slam_params_file(
        LaunchConfiguration('slam_params_file').perform(context),
        pkg_share,
    )
    rtabmap_db = os.path.expanduser(
        LaunchConfiguration('rtabmap_db').perform(context).strip())
    run_cslam = False
    if slam_algo == 'cslam':
        if lidar_type != '3d':
            print('[slam_nav] slam_algo=cslam requires lidar_type:=3d — falling back to slam_algo=2d')
            slam_algo = '2d'
        elif not _common.package_available('cslam'):
            print('[slam_nav] slam_algo=cslam requested but `cslam` is not built '
                  '(bash src/rosnav_bot/scripts/link_third_party.sh --cslam && '
                  'colcon build --packages-up-to cslam) — falling back')
            slam_algo = '3d' if _common.package_available('rtabmap_slam') else '2d'
        else:
            run_cslam = True
            slam_algo = '3d'
    if slam_algo == 'vslam':
        if not _common.package_available('rtabmap_slam'):
            print('[slam_nav] slam_algo=vslam requested but ros-humble-rtabmap-ros is not '
                  'installed (sudo apt install ros-humble-rtabmap-ros) — falling back to slam_algo=2d')
            slam_algo = '2d'
        elif not use_slam and not rtabmap_db:
            print('[slam_nav] slam:=false slam_algo:=vslam needs rtabmap_db:=/path/to.db — '
                  'falling back to AMCL on OccupancyGrid map')
            slam_algo = '2d'
        elif not use_slam and rtabmap_db and not os.path.isfile(rtabmap_db):
            print(f'[slam_nav] rtabmap_db not found: {rtabmap_db} — falling back to AMCL')
            slam_algo = '2d'
        elif use_slam and rtabmap_db:
            os.makedirs(os.path.dirname(os.path.abspath(rtabmap_db)) or '.', exist_ok=True)
    if slam_algo == 'multisensor':
        if not _common.package_available('rtabmap_slam'):
            print('[slam_nav] slam_algo=multisensor needs ros-humble-rtabmap-ros — '
                  'falling back to slam_algo=2d')
            slam_algo = '2d'
        elif use_slam and rtabmap_db:
            os.makedirs(os.path.dirname(os.path.abspath(rtabmap_db)) or '.', exist_ok=True)
    if slam_algo in ('cartographer', 'carto'):
        slam_algo = 'cartographer'
        if not _common.package_available('cartographer_ros'):
            print('[slam_nav] slam_algo=cartographer needs ros-humble-cartographer-ros '
                  '(sudo apt install ros-humble-cartographer-ros) — falling back to slam_algo=2d')
            slam_algo = '2d'
    if slam_algo == '3d' and lidar_type != '3d':
        print('[slam_nav] slam_algo=3d requires lidar_type:=3d — falling back to slam_algo=2d')
        slam_algo = '2d'
    if slam_algo == '3d':
        try:
            get_package_share_directory('rtabmap_slam')
        except Exception:
            print('[slam_nav] slam_algo=3d requested but ros-humble-rtabmap-ros is not '
                  'installed (sudo apt install ros-humble-rtabmap-ros) — falling back to slam_algo=2d')
            slam_algo = '2d'
            run_cslam = False

    world_path = _resolve_world_path(world_name_arg, world_arg, pkg_share)
    world_name = _resolve_world_name(world_name_arg, world_path)
    gazebo_world_name = _common.resolve_gazebo_world_name(world_path)
    terrain_world = world_name.startswith('outdoor') or world_name in ('multi_terrain', 'rough_terrain', 'ramp_park')
    if terrain_world:  # 4-wheel drive on uneven ground (urdf/robot_core.xacro); ROSNAV_4WD=0 keeps the 2-wheel base
        os.environ.setdefault('ROSNAV_4WD', '1')
        print(f"[slam_nav] terrain world: ROSNAV_4WD={os.environ['ROSNAV_4WD']}")

    spawn_x, spawn_y, spawn_z, spawn_yaw = _resolve_spawn(
        world_name,
        LaunchConfiguration('spawn_x').perform(context).strip(),
        LaunchConfiguration('spawn_y').perform(context).strip(),
        LaunchConfiguration('spawn_z').perform(context).strip(),
        LaunchConfiguration('spawn_yaw').perform(context).strip(),
    )
    map_prefix = _resolve_map_prefix(
        LaunchConfiguration('map_prefix').perform(context).strip(), world_name, pkg_share)
    exploration_boundary_raw = LaunchConfiguration('exploration_boundary').perform(context).strip()
    try:
        exploration_boundary = [float(v) for v in exploration_boundary_raw.split(',') if v.strip()] \
            if exploration_boundary_raw else []
    except ValueError:
        print(f'[slam_nav] exploration_boundary={exploration_boundary_raw!r} is not a valid '
              'comma-separated float list — ignoring (unbounded exploration).')
        exploration_boundary = []
    resume_session = LaunchConfiguration('resume_session').perform(context).strip().lower() \
        in ('true', '1', 'yes')
    session_state_path = f'{map_prefix}_session.json' if map_prefix else ''
    map_override = LaunchConfiguration('map_override').perform(context).strip()
    # A gs_mask_from_splat.py KeepoutFilter mask is already a plain Nav2 map
    # (trinary 0=occupied/254=free PGM+YAML) — same format map_server/
    # static_layer expect, so it can seed nav-on-map mode directly as a
    # GS-derived floor-plan prior instead of only subtracting space via
    # gs_keepout_mask's filter overlay. See concepts.md §31.
    map_yaml = os.path.expanduser(map_override) if map_override else _resolve_map_yaml(world_name, pkg_share)

    # scan_source:=camera -> /scan_raw comes from the depth camera (scripts/depth_to_scan.py), not the lidar
    scan_source = LaunchConfiguration('scan_source').perform(context).strip().lower()
    if scan_source not in ('lidar', 'camera'):
        print(f'[slam_nav] scan_source={scan_source!r} not recognized — using lidar')
        scan_source = 'lidar'
    if scan_source == 'camera' and lidar_type == '3d':
        print('[slam_nav] scan_source=camera ignored with lidar_type:=3d — using lidar')
        scan_source = 'lidar'
    # enable_contacts:=true -> contact sensor on the chassis (urdf/contact.xacro) + /contacts bridge.
    # Same mechanism as ROSNAV_GPS: the xacro reads the env var, set here before the URDF is expanded.
    if _common.truthy(LaunchConfiguration('enable_contacts').perform(context)):
        os.environ['ROSNAV_CONTACTS'] = '1'
        print('[slam_nav] enable_contacts:=true -> chassis contact sensor, /contacts bridged')
    enable_camera_arg = LaunchConfiguration('enable_camera').perform(context).strip().lower()
    enable_rgbd_arg = LaunchConfiguration('enable_rgbd').perform(context).strip().lower()
    enable_yolo_arg = LaunchConfiguration('enable_yolo').perform(context).strip().lower()
    terrain_live_camera_arg = LaunchConfiguration('terrain_live_camera').perform(context).strip().lower()
    terrain_live_camera = _common.truthy(terrain_live_camera_arg)
    # yolo_detector.py has nothing to detect on without the camera, so
    # enable_yolo:=true pulls it in even if enable_camera wasn't set explicitly.
    # slam_algo=3d also wants it: RTAB-Map's own bag-of-words loop closure
    # needs an RGB image on top of the lidar cloud (lidar ICP alone can
    # alias in geometrically repetitive aisles/corridors).
    # slam_algo=vslam|multisensor forces RGB-D; enable_rgbd:=true does the same for
    # depth-aware costmaps without switching SLAM; terrain_live_camera:=true needs
    # the same depth stream for camera_terrain_speed_mask.py (see concepts.md §37).
    enable_rgbd = 'true' if (
        slam_algo in ('vslam', 'multisensor', 'orbslam3', 'openvins') or _common.truthy(enable_rgbd_arg)
        or terrain_live_camera or scan_source == 'camera'
        or _common.truthy(LaunchConfiguration('click_goal').perform(context))   # click_to_goal reads the depth image
        # visual_reloc:=true runs RTAB-Map localization next to AMCL — needs the depth camera
        or _common.truthy(LaunchConfiguration('visual_reloc').perform(context))) else 'false'
    enable_camera = 'true' if (
        _common.truthy(enable_camera_arg) or _common.truthy(enable_yolo_arg)
        or _common.truthy(LaunchConfiguration('feature_viz').perform(context))
        or _common.truthy(LaunchConfiguration('trackability').perform(context))
        or _common.truthy(LaunchConfiguration('visual_health').perform(context))   # visual_health_map reads the camera image
        or _common.truthy(LaunchConfiguration('click_goal').perform(context))
        or slam_algo in ('3d', 'multisensor') or enable_rgbd == 'true') else 'false'
    urdf_filename = _common.urdf_filename_for(drive_type, robot_model)
    rsp = _common.rsp_include(
        pkg_share, os.path.join(pkg_share, 'urdf', urdf_filename), lidar_type=lidar_type,
        lidar3d_height=lidar3d_height, lidar3d_vfov_deg=lidar3d_vfov_deg,
        enable_camera=enable_camera, enable_rgbd=enable_rgbd)

    spawn_mode = LaunchConfiguration('spawn_mode').perform(context).strip().lower()
    if spawn_mode not in ('baked', 'dynamic'):
        print(f'[slam_nav] spawn_mode={spawn_mode!r} not recognized — using baked')
        spawn_mode = 'baked'

    urdf_path = os.path.join(pkg_share, 'urdf', urdf_filename)
    robot_entity_name = robot_name.perform(context)
    global_cam = _common.truthy(LaunchConfiguration('global_cam').perform(context))
    if spawn_mode == 'baked':
        gazebo_runtime_world_path = _common.baked_robot_world(
            world_path,
            pkg_share,
            robot_entity_name,
            spawn_x,
            spawn_y,
            spawn_z,
            spawn_yaw,
            urdf_path=urdf_path,
            lidar_type=lidar_type,
            lidar3d_height=lidar3d_height,
            lidar3d_vfov_deg=lidar3d_vfov_deg,
            enable_camera=enable_camera,
            enable_rgbd=enable_rgbd,
            global_cam=global_cam,
            render_quality=LaunchConfiguration('render_quality').perform(context).strip().lower() or 'off',
        )
    else:
        gazebo_runtime_world_path = world_path

    gazebo_server = _common.gazebo_server_action(gazebo_runtime_world_path, pkg_share)

    gazebo_client = GroupAction(
        condition=UnlessCondition(headless),
        actions=[
            _common.gazebo_client_action(pkg_share),
            _common.gz_camera_follow(robot_entity_name),
        ],
    )

    spawn_robot = (
        LogInfo(msg='[slam_nav] robot baked into Gazebo world before startup; dynamic spawn skipped.')
        if spawn_mode == 'baked'
        else _common.spawn_robot_node(
            gazebo_world_name, 'robot_description', robot_name, spawn_x, spawn_y, spawn_z, spawn_yaw)
    )

    # Recording overview camera → /global_cam/image. Baked into the temp world when
    # spawn_mode:=baked; otherwise spawned after Gazebo starts.
    global_cam_actions = []
    if global_cam:
        if spawn_mode != 'baked':
            global_cam_actions.append(
                _common.spawn_global_cam_node(
                    gazebo_world_name, spawn_x, spawn_y, spawn_z, spawn_yaw, pkg_share=pkg_share))
        global_cam_actions.append(Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge_global_cam',
            arguments=['--ros-args', '-p',
                       f'config_file:={os.path.join(pkg_share, "config", "gz_bridge_global_cam.yaml")}'],
            output='screen',
        ))
        global_cam_actions.append(LogInfo(
            msg='[slam_nav] global_cam:=true → /global_cam/image (recording overview)'))

    bridge_yaml = _common.gz_bridge_yaml(lidar_type, enable_rgbd == 'true', enable_imu=True)
    if slam_algo == 'openvins' and not (
            enable_rgbd == 'true' and _common.bridge_has_topic(bridge_yaml, '/imu')):
        raise RuntimeError(
            f'[slam_nav] slam_algo=openvins needs the RGB camera and /imu bridged '
            f'(enable_rgbd={enable_rgbd}, bridge={bridge_yaml} has /imu: '
            f'{_common.bridge_has_topic(bridge_yaml, "/imu")}) — refusing to start a blind VIO bridge')
    bridge_cfg = os.path.join(pkg_share, 'config', bridge_yaml)
    depth_scan = None
    if scan_source == 'camera':
        import tempfile
        import yaml
        # drop the lidar's /scan_raw so the camera is the only publisher on it
        entries = [e for e in (yaml.safe_load(open(bridge_cfg)) or []) if e.get('ros_topic_name') != '/scan_raw']
        bridge_cfg = os.path.join(tempfile.mkdtemp(prefix='rosnav_camscan_'), 'bridge.yaml')
        with open(bridge_cfg, 'w') as f:
            yaml.safe_dump(entries, f)
        depth_scan = Node(package='rosnav_bot', executable='depth_to_scan.py', name='depth_to_scan',
                          output='screen', parameters=[{'use_sim_time': True}])
        print('[slam_nav] scan_source:=camera -> /scan_raw built from the depth image (lidar bridge entry dropped)')
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['--ros-args', '-p', f'config_file:={bridge_cfg}'],
    )
    # feature_viz:=true -> ORB features + frame-to-frame tracks drawn on the camera image (/features_image);
    # feature_video:=/path/out.mp4 also records it. Needs the camera, so it pulls enable_camera in.
    feature_viz = None
    if (_common.truthy(LaunchConfiguration('feature_viz').perform(context))
            or _common.truthy(LaunchConfiguration('trackability').perform(context))):   # trackability reads its /track_quality
        feature_viz = Node(package='rosnav_bot', executable='feature_track_viz.py', name='feature_track_viz',
                           output='screen', parameters=[{
                               'use_sim_time': True,
                               'video_path': os.path.expanduser(LaunchConfiguration('feature_video').perform(context).strip())}])
        print('[slam_nav] feature_viz:=true -> /features_image'
              + (f' + video {LaunchConfiguration("feature_video").perform(context)}'
                 if LaunchConfiguration('feature_video').perform(context).strip() else ''))
    # trackability:=true -> /trackability grid (where the camera loses visual features) + /trackability_speed_limit
    trackability = (Node(package='rosnav_bot', executable='trackability_map.py', name='trackability_map',
                         output='screen', parameters=[{'use_sim_time': True}])
                    if _common.truthy(LaunchConfiguration('trackability').perform(context)) else None)
    # visual_health:=true -> tracking_lost_monitor + visual_health_map (writes /gs/speed_filter_mask).
    # All numeric thresholds below are untuned.
    visual_health = []
    if _common.truthy(LaunchConfiguration('visual_health').perform(context)):
        visual_health = [
            LogInfo(msg='[slam_nav] visual_health:=true -> tracking_lost_monitor + visual_health_map '
                        '(publishes /gs/speed_filter_mask; do not run with camera_terrain_speed_mask; thresholds untuned)'),
            Node(package='rosnav_bot', executable='tracking_lost_monitor.py', name='tracking_lost_monitor',
                 output='screen', parameters=[{
                     'use_sim_time': True,
                     'lost_topic': '/vslam/tracking_lost',
                     'lost_after': 2.0,         # untuned
                     'repeat_period': 5.0}]),   # untuned
            Node(package='rosnav_bot', executable='visual_health_map.py', name='visual_health_map',
                 output='screen', parameters=[{
                     'use_sim_time': True,
                     'image_topic': '/camera/image_raw',
                     'lost_topic': '/vslam/tracking_lost',
                     'mask_topic': '/gs/speed_filter_mask',
                     'map_frame': 'map',
                     'base_frame': 'base_link',
                     'health_threshold': 0.7,   # untuned
                     'min_speed': 0.5}]),       # untuned
        ]
    # click_goal:=true -> click a point in the camera image (rqt_image_view, "publish mouse click") = Nav2 goal there
    click_goal = (Node(package='rosnav_bot', executable='click_to_goal.py', name='click_to_goal',
                       output='screen', parameters=[{'use_sim_time': True}])
                  if _common.truthy(LaunchConfiguration('click_goal').perform(context)) else None)
    # map_jump_guard:=true -> /map_jump_count + /map_jump_size + a WARN whenever map->odom jumps (observer only)
    map_jump_guard = (Node(package='rosnav_bot', executable='map_jump_guard.py', name='map_jump_guard',
                           output='screen', parameters=[{'use_sim_time': True}])
                      if _common.truthy(LaunchConfiguration('map_jump_guard').perform(context)) else None)
    # ROSNAV_GPS=1: GNSS sensor on the robot (urdf/gps.xacro) -> /gps/fix through a small extra bridge.
    gps_bridges = []
    if os.environ.get('ROSNAV_GPS') == '1':
        gps_bridges.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge_gps',
                                arguments=['--ros-args', '-p', f'config_file:={os.path.join(pkg_share, "config", "gz_bridge_gps.yaml")}']))
    if os.environ.get('ROSNAV_CONTACTS') == '1':
        gps_bridges.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge_contacts',
                                arguments=['--ros-args', '-p', f'config_file:={os.path.join(pkg_share, "config", "gz_bridge_contacts.yaml")}']))
    # BRIDGE_SPLIT=1 (experiment): the single-threaded bridge also carries camera images (~15 MB/s) and was seen
    # delivering /clock, /odom, /imu in bursts with multi-second gaps; put the images in a second bridge process.
    extra_bridges = []
    if os.environ.get('BRIDGE_SPLIT') == '1':
        import tempfile
        import yaml
        entries = yaml.safe_load(open(bridge_cfg)) or []
        heavy = [e for e in entries if 'Image' in e.get('gz_type_name', '') or 'CameraInfo' in e.get('gz_type_name', '')
                 or e.get('ros_topic_name', '').startswith('/camera')]
        core = [e for e in entries if e not in heavy]
        tmp = tempfile.mkdtemp(prefix='rosnav_bridge_split_')
        for nm, ents in (('core', core), ('images', heavy)):
            with open(os.path.join(tmp, nm + '.yaml'), 'w') as f:
                yaml.safe_dump(ents, f)
        ros_gz_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge_core',
                             arguments=['--ros-args', '-p', f'config_file:={tmp}/core.yaml'])
        if heavy:
            extra_bridges.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge_images',
                                      arguments=['--ros-args', '-p', f'config_file:={tmp}/images.yaml']))
        print(f'[slam_nav] BRIDGE_SPLIT: {len(core)} core topics + {len(heavy)} image topics in separate bridge processes')

    # Lidar filter chain: raw Gazebo scan (/scan_raw) in, cleaned /scan out.
    # With lidar_type:=3d, pointcloud_to_scan projects /points → /scan_raw first.
    # Optional scan_quality_gate drops malformed frames before SLAM/Nav2 see them.
    scan_gate = _common.truthy(LaunchConfiguration('scan_gate').perform(context))
    if scan_gate and lidar_type == '3d':
        # The 2D scan is a thin slice of the 3D cloud: in open terrain it is legitimately ~100% empty, the
        # gate rejects it, /scan goes stale and collision_monitor latches STOP ("sensor_dead") -> robot never
        # moves. 3D SLAM uses /points, not /scan, so the gate protects nothing here.
        print('[slam_nav] lidar_type=3d: scan_gate disabled (empty slice scans are valid in open terrain)')
        scan_gate = False
    laser_filter = _common.laser_filter_node(
        pkg_share, filtered_out=('scan_pre' if scan_gate else 'scan'))
    scan_quality_gate = (
        _common.scan_quality_gate_node(inf_is_free=(scan_source == 'camera')) if scan_gate else None)
    # Always on, not a toggle: the gz drive plugin's own TF is routed off
    # /tf (see gazebo_control*.xacro), so the localization filter node is the
    # only thing that can publish odom->base_link — without it nothing does.
    localization_filter = LaunchConfiguration('localization_filter').perform(context).strip().lower()
    ekf_filter = _common.localization_filter_node(pkg_share, filter_type=localization_filter)
    points_to_scan = (
        _common.pointcloud_to_scan_node(
            # keep the same WORLD-height band (0.30-0.80 m) when the 3D lidar mount height changes; the band is
            # relative to the sensor, so a taller mount with the old fixed band projected nothing (100% NaN scans)
            min_height=0.05 + (0.25 - float(lidar3d_height or 0.25)),
            max_height=0.55 + (0.25 - float(lidar3d_height or 0.25)),
            ground_segment=_common.truthy(LaunchConfiguration('ground_segment').perform(context)))
        if lidar_type == '3d' else None)
    # Optional: /points -> /points_filtered (crop + sensor-frame ground removal + voxel) for RTAB-Map's cloud input only.
    cloud_filter_on = _common.truthy(LaunchConfiguration('cloud_filter').perform(context))
    cloud_filter = (
        _common.cloud_filter_node(ground_z=-(float(lidar3d_height or 0.25) - 0.08))
        if (cloud_filter_on and lidar_type == '3d') else None)
    rtab_cloud_topic = '/points_filtered' if cloud_filter is not None else '/points'
    # Slope-aware /points -> /points_traversability (costmap marks steep slopes/steps, not the ground)
    terrain_trav = (
        Node(package='rosnav_bot', executable='terrain_traversability.py', name='terrain_traversability',
             output='screen', parameters=[{'use_sim_time': True}])
        if lidar_type == '3d' else None)

    # Patch the BT path placeholder before passing params to nav2.
    nav2_params_name = _common.nav2_params_filename(controller, drive_type, ROS_DISTRO)
    _raw_params = os.path.join(pkg_share, 'config', nav2_params_name)
    if os.environ.get('ROSNAV_NAV2_PARAMS'):  # A/B benchmarking: run with an alternative params file (absolute path)
        _raw_params = os.path.expanduser(os.environ['ROSNAV_NAV2_PARAMS'])
        print(f'[slam_nav] ROSNAV_NAV2_PARAMS override: {_raw_params}')
    _params_file = _common.patch_pkg_share_placeholder(_raw_params, pkg_share)
    _params_file = _common.apply_planner(
        _params_file, LaunchConfiguration('planner').perform(context))
    if not use_slam:
        # Saved maps are spawn-relative (SLAM's map origin = the robot's spawn, as in multi_robot), so the
        # robot starts at map (0,0,0); passing the world spawn put AMCL 2.00 m off on cafe (docs/BUGS.md #3).
        _params_file = _common.apply_spawn_initial_pose(_params_file, 0.0, 0.0, 0.0)
    _enabled_filters = set()
    if LaunchConfiguration('gs_keepout_mask').perform(context).strip():
        _enabled_filters.add('keepout_filter')
    if LaunchConfiguration('gs_privacy_mask').perform(context).strip():
        _enabled_filters.add('binary_filter')
    if LaunchConfiguration('gs_speed_mask').perform(context).strip() or terrain_live_camera:
        _enabled_filters.add('speed_filter')
    if (int(LaunchConfiguration('dynamic_obstacles').perform(context).strip() or 0) > 0
            or LaunchConfiguration('dynobs_pipeline').perform(context).strip().lower() in ('cv', 'external')):
        _enabled_filters.add('dynobs_keepout_filter')
    _params_file = _common.strip_inert_filters(_params_file, _enabled_filters)
    if scan_source == 'camera':
        _params_file = _common.apply_camera_scan_mode(_params_file)
    lite = LaunchConfiguration('profile').perform(context).strip().lower() == 'lite'
    if lite:
        _params_file = _common.apply_lite_profile(_params_file)
    _max_speed = float(LaunchConfiguration('max_speed').perform(context).strip() or 0)
    if _max_speed > 0:
        _params_file = _common.apply_max_speed(_params_file, _max_speed)
    if _common.truthy(LaunchConfiguration('dwb_footprint').perform(context)):
        _params_file = _common.apply_dwb_footprint(_params_file)
    if not _common.truthy(LaunchConfiguration('global_scan').perform(context)):
        _params_file = _common.drop_global_scan(_params_file)
    local_scan_cloud = _common.truthy(LaunchConfiguration('local_scan_cloud').perform(context))
    if local_scan_cloud:
        _params_file = _common.use_odom_scan_cloud(_params_file)
        scan_cloud_node = Node(package='rosnav_bot', executable='scan_to_odom_cloud.py',
                               name='scan_to_odom_cloud', output='screen',
                               parameters=[{'use_sim_time': True}])
    else:
        scan_cloud_node = LogInfo(msg='[slam_nav] local_scan_cloud off — local costmap reads /scan directly.')

    use_vslam_localize = (not use_slam) and slam_algo == 'vslam'
    # ORB-SLAM3 (docker/orb_slam3/) runs as a separate sidecar container, not
    # a node this launch file can start in-process (GPL/build isolation, see
    # that dir's README) — this only starts orb_slam3_occupancy_bridge.py,
    # which turns its map->odom TF + the depth camera into a real /map
    # OccupancyGrid. Unlike every other slam_algo, this ignores `slam:=`
    # (mapping vs localizing is the sidecar's own concern, via its
    # SaveAtlasToFile/LoadAtlasFromFile — see docker/orb_slam3/README.md).
    use_orbslam3 = (slam_algo == 'orbslam3')
    # OpenVINS (docker/openvins/) is likewise a GPLv3 sidecar (MSCKF VIO on
    # RGB + /imu). This starts openvins_pose_bridge.py (global pose -> map->odom
    # TF) plus the generic orb_slam3_occupancy_bridge.py to build /map from
    # that TF + the depth camera.
    use_openvins = (slam_algo == 'openvins')

    # Loop-closure corrections (slam_toolbox/cartographer/RTAB-Map all jump
    # map->odom on a match) leave stale obstacle_layer marks at the
    # pre-correction cell address until re-observed — only relevant with a
    # live map->odom source, not nav-on-map (AMCL) mode.
    ghost_clear = (
        Node(
            package='rosnav_bot',
            executable='costmap_ghost_clear.py',
            name='costmap_ghost_clear',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ) if (use_slam or use_vslam_localize or use_orbslam3 or use_openvins) else None
    )

    if use_slam and slam_algo == 'vslam':
        slam_or_localization = TimerAction(
            period=5.0,
            actions=[_common.rtabmap_vslam_node(
                localization=False,
                database_path=rtabmap_db,
                octomap=octomap,
                variant=_common.resolve_vslam_variant(LaunchConfiguration('vslam_variant').perform(context), scan_source),
                features=LaunchConfiguration('vslam_features').perform(context),
            )],
        )
    elif use_slam and slam_algo == 'multisensor':
        slam_or_localization = TimerAction(
            period=5.0,
            actions=[_common.rtabmap_multisensor_node(
                lidar_type=lidar_type,
                octomap=octomap,
                database_path=rtabmap_db,
            )],
        )
    elif use_slam and slam_algo == 'cartographer':
        slam_or_localization = TimerAction(
            period=5.0,
            actions=_common.cartographer_slam_nodes(pkg_share, use_imu=True),
        )
    elif use_slam and slam_algo == '3d':
        # RTAB-Map lidar SLAM: consumes the *existing* wheel /odom directly (like
        # slam_toolbox does) instead of running RTAB-Map's own icp_odometry — that
        # keeps this a drop-in swap with exactly one odom->base_link TF publisher
        # (ekf_filter_node, fusing wheel odom + IMU), avoiding a two-parent TF
        # conflict. RTAB-Map only adds the map->odom layer on top, same as
        # slam_toolbox/AMCL today.
        slam_or_localization = TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='rtabmap_slam',
                    executable='rtabmap',
                    output='screen',
                    parameters=[{
                        'use_sim_time': True,
                        'frame_id': 'base_link',
                        'odom_frame_id': 'odom',
                        'map_frame_id': 'map',
                        'subscribe_depth': False,
                        # RGB (no depth) from the existing docking/YOLO camera: gives
                        # RTAB-Map's bag-of-words detector real image features for loop
                        # closure hypotheses, on top of the lidar cloud. Registration
                        # (the actual transform estimate) still comes from ICP below —
                        # the image is only used to *recognize* a place, not to localize
                        # against it, so this doesn't need camera-lidar extrinsic calib
                        # beyond the URDF's static TF.
                        'subscribe_rgb': False,  # RGB nodes had 0 stored features -> every loop closure rejected; use scan-only ICP closures
                        'subscribe_scan_cloud': True,
                        'approx_sync': True,
                        'wait_for_transform': 0.2,
                        # Match ros_gz_bridge RELIABLE camera pubs (1=Reliable).
                        'qos_image': 1,
                        'qos_camera_info': 1,
                        'qos': 1,
                        # RTAB-Map's internal parameters are strings:
                        'Reg/Strategy': '1',           # ICP registration; RGB is loop-closure-only
                        'Icp/PointToPlane': 'true',
                        'Icp/PointToPlaneMinComplexity': '0.005',  # default 0.02 disables point-to-plane in room-like scans
                        'RGBD/ProximityBySpace': 'true',
                        # Values from introlab/rtabmap_ros rtabmap_examples/lidar3d.launch.py
                        'Reg/Force3DoF': os.environ.get('RTAB_FORCE3DOF', 'false' if terrain_world else 'true'),  # planar ground robot; 'false' for slopes
                        'Icp/Iterations': '10',
                        'Icp/Epsilon': '0.001',
                        'Icp/PointToPlaneK': '20',
                        'Icp/PointToPlaneRadius': '0',
                        'Icp/MaxTranslation': '3',
                        'Icp/Strategy': '1',
                        'Icp/VoxelSize': '0.1',
                        'Icp/MaxCorrespondenceDistance': '1.0',
                        'Icp/OutlierRatio': '0.7',
                        'Icp/CorrespondenceRatio': '0.2',  # min overlap to accept a loop closure
                        'RGBD/AngularUpdate': '0.05',
                        'RGBD/LinearUpdate': '0.05',
                        'RGBD/ProximityMaxGraphDepth': '0',
                        'Mem/NotLinkedNodesKept': 'false',
                        'Mem/STMSize': '30',
                        'Grid/Sensor': '0',             # occupancy grid from the lidar cloud, not depth
                        # Ground removal by height, not by normals. The 16-channel lidar's ground
                        # returns are a few sparse rings (0.25 m mount, +/-10 deg: first ring at
                        # ~1.4 m); normal-based segmentation (the default) cannot tell a ring arc
                        # from a low obstacle, and ~7% of wall cells in a maze run were ghost arcs
                        # 0.5-3 m from any real wall. The same two values the depth-camera branch
                        # in _common.py uses.
                        # Outdoor heightmap worlds are the exception: a fixed 0.08 m height cut
                        # turns every slope into a wall, so use normals + a 35 deg ground angle.
                        'Grid/NormalsSegmentation': 'true' if terrain_world else 'false',
                        'Grid/MaxGroundAngle': '35',
                        'Grid/NormalK': '30',
                        'Grid/MaxGroundHeight': '0.0' if terrain_world else '0.08',
                        # RTAB-Map still projects a 2D nav_msgs/OccupancyGrid onto /map for
                        # Nav2 either way; Grid/3D only switches whether it *also* assembles
                        # the full 3D voxel grid that /octomap_binary and /octomap_full are
                        # built from (empty topics when false — see octomap:=true arg).
                        'Grid/3D': 'true' if octomap else 'false',
                        'Grid/CellSize': '0.05',
                        'Grid/RangeMax': '20.0',
                        # NoiseFilteringRadius defaults to 0 (disabled); the 16-channel 3D
                        # lidar's sparse vertical resolution makes normal-based ground
                        # segmentation (Grid/NormalsSegmentation) noisy, sprinkling spurious
                        # "obstacle" cells across otherwise-flat ground. Filter isolated points
                        # before classification.
                        'Grid/NoiseFilteringRadius': '0.1',
                        'Grid/NoiseFilteringMinNeighbors': '5',
                        # Carve FREE cells along sensor->ground-hit rays instead of only
                        # marking cells with a direct point hit — otherwise the area right
                        # around the robot (rarely hit directly at this lidar's sparse
                        # vertical resolution) stays UNKNOWN/OCCUPIED.
                        'Grid/RayTracing': 'true',
                        # Filter small isolated "obstacle" clusters (ground-plane noise at
                        # this vertical resolution) instead of letting them poison the map.
                        'Grid/ClusterRadius': '0.2',
                        'Grid/MinClusterSize': '20',
                        'Mem/IncrementalMemory': 'true',  # mapping mode (vs. localization)
                    }],
                    remappings=[('odom', '/odom'), ('scan_cloud', rtab_cloud_topic)],
                    arguments=['-d'],  # fresh database each run — no stale map from a previous session
                )
            ],
        )
    elif use_openvins:
        slam_or_localization = TimerAction(
            period=5.0,
            actions=[
                LogInfo(msg='[slam_nav] slam_algo=openvins: starting the pose bridge only — the '
                            'OpenVINS tracker runs in a separate container you start yourself: '
                            '`docker compose up openvins` (see docker/openvins/README.md). '
                            'map->odom is published only once /ov_msckf/poseimu arrives '
                            'with an acceptable covariance.'),
                Node(
                    package='rosnav_bot',
                    executable='openvins_pose_bridge.py',
                    name='openvins_pose_bridge',
                    output='screen',
                    parameters=[{
                        'use_sim_time': True,
                        'pose_topic': '/ov_msckf/poseimu',
                        'map_frame': 'map', 'odom_frame': 'odom',
                        'base_frame': 'base_link', 'imu_frame': 'imu_link',
                        'stale_after_s': 0.5, 'max_hold_s': 5.0,
                        'max_pos_var': 0.25, 'max_rot_var': 0.1,
                        'jump_threshold_m': 1.0, 'jump_threshold_rad': 0.5,
                    }],
                ),
                Node(
                    package='rosnav_bot',
                    executable='orb_slam3_occupancy_bridge.py',
                    name='openvins_occupancy_bridge',
                    output='screen',
                    parameters=[{'use_sim_time': True}],
                ),
            ],
        )
    elif use_orbslam3:
        # Not gated by use_slam (unlike every branch above/below) — the ORB-SLAM3
        # sidecar owns its own mapping-vs-localizing state (SaveAtlasToFile /
        # LoadAtlasFromFile, see docker/orb_slam3/README.md), so slam:= doesn't
        # apply here the way it does to the native backends. Must come before the
        # bare `elif use_slam:` fallback below, or slam:=true (the default) would
        # silently fall through to slam_toolbox instead.
        slam_or_localization = TimerAction(
            period=5.0,
            actions=[
                LogInfo(msg='[slam_nav] slam_algo=orbslam3: starting the occupancy-grid bridge '
                            'only — the ORB-SLAM3 tracker itself runs in a separate container '
                            'and must be started yourself: `docker compose up orb_slam3` (see '
                            'docker/orb_slam3/README.md) or '
                            '`docker/orb_slam3/build_bare_metal.sh` for a no-Docker build. '
                            '/map stays all-unknown until it publishes map->odom TF.'),
                Node(
                    package='rosnav_bot',
                    executable='orb_slam3_occupancy_bridge.py',
                    name='orb_slam3_occupancy_bridge',
                    output='screen',
                    parameters=[{'use_sim_time': True}],
                ),
            ],
        )
    elif use_slam:
        _lifelong_exe = os.path.join(
            get_package_share_directory('slam_toolbox').replace('/share/', '/lib/'),
            'lifelong_slam_toolbox_node')
        if slam_toolbox_mode == 'lifelong' and not os.path.isfile(_lifelong_exe):
            print('[slam_nav] slam_toolbox_mode=lifelong requested but lifelong_slam_toolbox_node is '
                  'not installed with this slam_toolbox build — falling back to online_async')
            slam_toolbox_mode = 'online_async'
        if slam_toolbox_mode not in ('online_async', 'online_sync', 'lifelong'):
            print(f'[slam_nav] unknown slam_toolbox_mode={slam_toolbox_mode!r} — using online_async')
            slam_toolbox_mode = 'online_async'

        if slam_toolbox_mode == 'lifelong':
            # No launch file ships lifelong_slam_toolbox_node (only async/sync do) —
            # run the node directly, same pattern as _common.cartographer_slam_nodes.
            _lifelong_params_file = (
                slam_params_file_override
                or os.path.join(pkg_share, 'config', 'mapper_params_lifelong.yaml')
            )
            slam_or_localization = TimerAction(
                period=5.0,
                actions=[Node(
                    package='slam_toolbox',
                    executable='lifelong_slam_toolbox_node',
                    name='slam_toolbox',
                    output='screen',
                    parameters=[
                        _lifelong_params_file,
                        {'use_sim_time': True},
                    ],
                )],
            )
        else:
            _mode_launch_file = 'online_sync_launch.py' if slam_toolbox_mode == 'online_sync' else 'online_async_launch.py'
            _mode_params_file = (
                'mapper_params_online_sync.yaml' if slam_toolbox_mode == 'online_sync'
                else 'mapper_params_online_async.yaml')
            _slam_params_file = (
                slam_params_file_override
                or os.path.join(pkg_share, 'config', _mode_params_file)
            )
            # Started directly (the stock launch file is just this one Node) so it can respawn:
            # slam_toolbox sometimes hangs ~30 s in; slam_stall_watchdog.py kills it and respawn
            # brings up a fresh one. Same node/params as slam_toolbox's online_*_launch.py.
            _slam_exe = 'sync_slam_toolbox_node' if slam_toolbox_mode == 'online_sync' else 'async_slam_toolbox_node'
            slam_or_localization = TimerAction(
                period=5.0,
                actions=[
                    Node(
                        package='slam_toolbox',
                        executable=_slam_exe,
                        name='slam_toolbox',
                        output='screen',
                        parameters=[_slam_params_file, {'use_sim_time': True}],
                        respawn=True,
                        respawn_delay=2.0,
                    )
                ],
            )
    elif use_vslam_localize:
        slam_or_localization = TimerAction(
            period=5.0,
            actions=[
                LogInfo(msg=f'[slam_nav] VSLAM localization from {rtabmap_db}'),
                _common.rtabmap_vslam_node(
                    localization=True,
                    database_path=rtabmap_db,
                    octomap=octomap,
                    variant=_common.resolve_vslam_variant(LaunchConfiguration('vslam_variant').perform(context), scan_source),
                features=LaunchConfiguration('vslam_features').perform(context),
                ),
            ],
        )
    else:
        slam_or_localization = LogInfo(msg=f'[slam_nav] SLAM disabled — loading map: {map_yaml}')

    if use_slam or use_vslam_localize or use_orbslam3 or use_openvins:
        # Nav2 navigation only — /map (+ map→odom) comes from SLAM or VSLAM localize.
        # tf_relay:=true (experiment for the controller map->odom freeze): Nav2 listens to
        # /tf_nav,/tf_static_nav fed by one local relay node instead of /tf directly.
        tf_relay_on = LaunchConfiguration('tf_relay').perform(context).strip().lower() in ('true', '1')
        relay_actions = []
        if tf_relay_on:
            print('[slam_nav] tf_relay ENABLED — Nav2 /tf -> /tf_nav, /tf_static -> /tf_static_nav')
            relay_actions = [
                Node(package='rosnav_bot', executable='tf_relay.py', name='tf_relay',
                     output='screen',
                     parameters=[{'use_sim_time': True,
                                  'restamp': _common.truthy(
                                      LaunchConfiguration('tf_relay_restamp').perform(context)),
                                  'drop_regex': LaunchConfiguration('tf_relay_drop').perform(context)}]),
                SetRemap(src='/tf', dst='/tf_nav'),
                SetRemap(src='/tf_static', dst='/tf_static_nav'),
            ]
        # controller:=mpc — scripts/mpc_controller.py (true NLP MPC) drives /cmd_vel_nav from the
        # global /plan. controller_server still runs (DWB params) for FollowPath goal/progress
        # checking, but its velocity goes to an unused topic via this package's navigation launch.
        use_mpc = controller in ('mpc', 'lqr', 'ttc')   # same node, solver:=<controller>
        nav2_launch_file = (
            os.path.join(pkg_share, 'launch', 'nav2_navigation_global_tf.launch.py') if use_mpc else
            os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py'))
        nav2_launch_args = {'use_sim_time': 'true', 'params_file': _params_file}
        if lite:
            nav2_launch_args['use_composition'] = 'True'   # one process for Nav2 servers
        mpc_actions = []
        if use_mpc:
            nav2_launch_args['controller_cmd_vel'] = 'cmd_vel_nav_dwb_unused'
            mpc_actions = [
                LogInfo(msg=f'[slam_nav] controller:={controller} — mpc_controller node (solver={controller}) '
                            'publishes /cmd_vel_nav; controller_server output -> cmd_vel_nav_dwb_unused'),
                Node(package='rosnav_bot', executable='mpc_controller.py', name='mpc_controller',
                     output='screen', parameters=[{'use_sim_time': True, 'solver': controller}]),
            ]
        nav2 = TimerAction(
            period=8.0 if not tf_relay_on else 7.0,
            actions=relay_actions[:1] + [GroupAction(relay_actions[1:] + [
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(nav2_launch_file),
                    launch_arguments=nav2_launch_args.items(),
                )
            ] + mpc_actions)],
        )
    elif controller == 'ttc':
        # controller:=ttc on a prebuilt map (AMCL): bringup_launch.py has no hook to move controller_server's cmd_vel, so
        # localization (map_server + AMCL) and navigation are started separately, as the SLAM branch does for mpc/lqr/ttc.
        # NEVER RUN: first live use is the smoke trial of the second pilot (docs/COMMIT_SIDE_PROPOSAL.md).
        nav2 = TimerAction(
            period=8.0,
            actions=[
                LogInfo(msg='[slam_nav] controller:=ttc (AMCL): localization_launch + global-tf navigation + '
                            'mpc_controller node (solver=ttc) on /cmd_vel_nav'),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(
                        get_package_share_directory('nav2_bringup'), 'launch', 'localization_launch.py')),
                    launch_arguments={'use_sim_time': 'true', 'map': map_yaml, 'params_file': _params_file}.items(),
                ),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'nav2_navigation_global_tf.launch.py')),
                    launch_arguments={'use_sim_time': 'true', 'params_file': _params_file,
                                      'controller_cmd_vel': 'cmd_vel_nav_dwb_unused'}.items(),
                ),
                Node(package='rosnav_bot', executable='mpc_controller.py', name='mpc_controller', output='screen',
                     parameters=[{'use_sim_time': True, 'solver': 'ttc'}]),
            ],
        )
    else:
        if controller in ('mpc', 'lqr'):
            print(f'[slam_nav] controller:={controller} is only wired for SLAM/VSLAM modes (slam:=true / '
                  'vslam / orbslam3); this prebuilt-map (AMCL) run uses DWB instead')
        nav2 = TimerAction(
            period=8.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(
                            get_package_share_directory('nav2_bringup'),
                            'launch',
                            'bringup_launch.py',
                        )
                    ),
                    launch_arguments={
                        'use_sim_time': 'true',
                        'map': map_yaml,
                        'params_file': _params_file,
                        'slam': 'False',
                    }.items(),
                )
            ],
        )

    # ── GS keepout costmap filter (optional) ────────────────────────────────
    # See concepts.md §28 and scripts/gs_mask_from_splat.py — nav2_params.yaml
    # always lists the keepout_filter plugin (inert without a live
    # /gs/costmap_filter_info), this just starts the two nodes that publish it.
    gs_keepout_mask = LaunchConfiguration('gs_keepout_mask').perform(context).strip()
    if gs_keepout_mask:
        gs_keepout_filter_params = os.path.join(pkg_share, 'config', 'gs_keepout_filter.yaml')
        gs_keepout_group = TimerAction(
            period=9.0,
            actions=[
                LogInfo(msg=f'[slam_nav] GS keepout filter ENABLED — mask={gs_keepout_mask}'),
                Node(
                    package='nav2_map_server',
                    executable='map_server',
                    name='filter_mask_server',
                    output='screen',
                    parameters=[gs_keepout_filter_params, {
                        'use_sim_time': True,
                        'yaml_filename': gs_keepout_mask,
                    }],
                ),
                Node(
                    package='nav2_map_server',
                    executable='costmap_filter_info_server',
                    name='costmap_filter_info_server',
                    output='screen',
                    parameters=[gs_keepout_filter_params, {'use_sim_time': True}],
                ),
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_gs_keepout',
                    output='screen',
                    parameters=[{
                        'use_sim_time': True,
                        'autostart': True,
                        'node_names': ['filter_mask_server', 'costmap_filter_info_server'],
                    }],
                ),
            ],
        )
    else:
        gs_keepout_group = LogInfo(msg='[slam_nav] GS keepout filter disabled (gs_keepout_mask not set).')

    # ── GS binary (privacy-zone) costmap filter (optional) ──────────────────
    # See concepts.md §38 and scripts/gen_privacy_zone_mask.py — a plain
    # bool flip (BinaryFilter) instead of KeepoutFilter's no-go or
    # SpeedFilter's grading: nav2_params.yaml's binary_filter block publishes
    # it on `privacy_zone_state`, and yolo_detector.py subscribes to mute
    # inference while inside the masked zone.
    gs_privacy_mask = LaunchConfiguration('gs_privacy_mask').perform(context).strip()
    if gs_privacy_mask:
        gs_binary_filter_params = os.path.join(pkg_share, 'config', 'gs_binary_filter.yaml')
        gs_binary_group = TimerAction(
            period=9.0,
            actions=[
                LogInfo(msg=f'[slam_nav] GS binary (privacy-zone) filter ENABLED — mask={gs_privacy_mask}'),
                Node(
                    package='nav2_map_server',
                    executable='map_server',
                    name='gs_binary_filter_mask_server',
                    output='screen',
                    parameters=[gs_binary_filter_params, {
                        'use_sim_time': True,
                        'yaml_filename': gs_privacy_mask,
                    }],
                ),
                Node(
                    package='nav2_map_server',
                    executable='costmap_filter_info_server',
                    name='gs_binary_costmap_filter_info_server',
                    output='screen',
                    parameters=[gs_binary_filter_params, {'use_sim_time': True}],
                ),
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_gs_binary',
                    output='screen',
                    parameters=[{
                        'use_sim_time': True,
                        'autostart': True,
                        'node_names': ['gs_binary_filter_mask_server', 'gs_binary_costmap_filter_info_server'],
                    }],
                ),
            ],
        )
    else:
        gs_binary_group = LogInfo(msg='[slam_nav] GS binary (privacy-zone) filter disabled (gs_privacy_mask not set).')

    # ── GS speed costmap filter (optional) ──────────────────────────────────
    # See concepts.md §30 and scripts/gs_speed_mask_from_splat.py — density-
    # graded slow zones instead of gs_keepout_mask's binary no-go. Distinct
    # node names from the keepout group above so both can run together.
    #
    # terrain_live_camera:=true (concepts.md §37) takes priority over a static
    # gs_speed_mask file: camera_terrain_speed_mask.py becomes the mask
    # *publisher* itself (publishing straight to /gs/speed_filter_mask), so
    # the static map_server (gs_speed_filter_mask_server) is skipped — only
    # gs_speed_costmap_filter_info_server is still needed, since the
    # type/base/multiplier config is source-agnostic.
    gs_speed_mask = LaunchConfiguration('gs_speed_mask').perform(context).strip()
    if terrain_live_camera:
        gs_speed_filter_params = os.path.join(pkg_share, 'config', 'gs_speed_filter.yaml')
        gs_speed_group = TimerAction(
            period=9.0,
            actions=[
                LogInfo(msg='[slam_nav] Terrain live-camera speed filter ENABLED '
                            '(camera_terrain_speed_mask.py) — gs_speed_mask ignored if set.'),
                Node(
                    package='rosnav_bot',
                    executable='camera_terrain_speed_mask.py',
                    name='camera_terrain_speed_mask',
                    output='screen',
                    parameters=[{'use_sim_time': True}],
                ),
                Node(
                    package='nav2_map_server',
                    executable='costmap_filter_info_server',
                    name='gs_speed_costmap_filter_info_server',
                    output='screen',
                    parameters=[gs_speed_filter_params, {'use_sim_time': True}],
                ),
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_gs_speed',
                    output='screen',
                    parameters=[{
                        'use_sim_time': True,
                        'autostart': True,
                        'node_names': ['gs_speed_costmap_filter_info_server'],
                    }],
                ),
            ],
        )
    elif gs_speed_mask:
        gs_speed_filter_params = os.path.join(pkg_share, 'config', 'gs_speed_filter.yaml')
        gs_speed_group = TimerAction(
            period=9.0,
            actions=[
                LogInfo(msg=f'[slam_nav] GS speed filter ENABLED — mask={gs_speed_mask}'),
                Node(
                    package='nav2_map_server',
                    executable='map_server',
                    name='gs_speed_filter_mask_server',
                    output='screen',
                    parameters=[gs_speed_filter_params, {
                        'use_sim_time': True,
                        'yaml_filename': gs_speed_mask,
                    }],
                ),
                Node(
                    package='nav2_map_server',
                    executable='costmap_filter_info_server',
                    name='gs_speed_costmap_filter_info_server',
                    output='screen',
                    parameters=[gs_speed_filter_params, {'use_sim_time': True}],
                ),
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_gs_speed',
                    output='screen',
                    parameters=[{
                        'use_sim_time': True,
                        'autostart': True,
                        'node_names': ['gs_speed_filter_mask_server', 'gs_speed_costmap_filter_info_server'],
                    }],
                ),
            ],
        )
    else:
        gs_speed_group = LogInfo(msg='[slam_nav] GS speed filter disabled (gs_speed_mask not set).')

    # ── RViz ──────────────────────────────────────────────────────────────
    # Independent of `headless` — that flag controls Gazebo's GPU-heavy 3D
    # client only. RViz has its own renderer and is useful precisely when
    # Gazebo's client is skipped (e.g. watching the map build without
    # paying Gazebo's rendering cost).
    #
    # Per-mode config instead of one do-everything file: rviz2's Ogre1 GL
    # backend segfaults on startup on this box whenever both the
    # SlamToolboxPlugin panel and the Navigation 2 panel are docked at once
    # (confirmed via gdb — crash is in RenderWindowImpl::resize during the
    # initial dock-layout resize storm), so no config may combine them.
    if slam_algo == '3d' or lidar_type == '3d':
        rviz_config_name = 'lidar3d.rviz'  # coloured 3D cloud (/points) + octomap + pose-graph path
    elif slam_algo != '2d':
        rviz_config_name = 'vslam.rviz'
        if any(_common.truthy(LaunchConfiguration(a).perform(context)) for a in ('trackability', 'feature_viz', 'click_goal')):
            rviz_config_name = 'visual_nav.rviz'   # vslam.rviz + ORB tracking picture + trackability overlay
    elif use_slam:
        rviz_config_name = 'slam_explore.rviz'
    elif enable_camera == 'true' or enable_rgbd == 'true':
        rviz_config_name = 'cam_nav.rviz'
    else:
        rviz_config_name = 'localization.rviz'
    print(f'[slam_nav] RViz config: {rviz_config_name} '
          f'(slam_algo={slam_algo}, slam={use_slam}, enable_camera={enable_camera}, '
          f'enable_rgbd={enable_rgbd})')
    rviz2 = GroupAction(
        condition=IfCondition(rviz),
        actions=[Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(pkg_share, 'rviz', rviz_config_name)],
            output='screen')])

    # ── Optional cmd_vel chain: lane keeping, then adaptive cruise, then the collision monitor.
    # Both flags default off, so the monitor still reads /cmd_vel.
    adas_on = _common.truthy(LaunchConfiguration('adas').perform(context))
    lane_on = _common.truthy(LaunchConfiguration('lane_keep').perform(context))
    cmd_upstream = 'cmd_vel'
    twist_filters = []
    if lane_on:
        twist_filters.append(_common.twist_chain_node(
            'lane_keeping.py', 'lane_keeping', cmd_upstream, 'cmd_vel_lane'))
        cmd_upstream = 'cmd_vel_lane'
    if adas_on:
        twist_filters.append(_common.twist_chain_node(
            'adas_acc.py', 'adas_acc', cmd_upstream, 'cmd_vel_adas'))
        cmd_upstream = 'cmd_vel_adas'

    # ── Safety Layer: Collision Monitor ───────────────────────────────────
    safety = LaunchConfiguration('safety')
    collision_monitor = GroupAction(
        condition=IfCondition(safety),
        actions=[
            LogInfo(msg='[slam_nav] Collision monitor ENABLED (starting in 15s)…'),
            TimerAction(
                period=15.0,
                actions=[Node(
                    package='rosnav_bot',
                    executable='collision_monitor.py',
                    name='collision_monitor',
                    output='screen',
                    parameters=[{
                        'stop_distance':     0.42,
                        'slowdown_distance': 0.6,
                        'front_angle_deg':   120.0,
                        # Footprint is 0.25 m half-width: a wall or door jamb off to the side must not block driving.
                        'corridor_half_width': 0.30,
                        'watch_all_around':  False,
                        'relay_mode':        True,
                        'use_sim_time':      True,
                    }],
                    remappings=[
                        ('cmd_vel_nav', cmd_upstream),
                        ('cmd_vel',     'cmd_vel_safe'),
                    ],
                )]
            ),
        ]
    )

    # The gz bridge only forwards /cmd_vel_safe to the robot (config/gz_bridge.yaml) and the
    # collision monitor is the only thing publishing it, so safety:=false used to leave a robot
    # that could not move. Plain relay keeps Nav2 / teleop working without the monitor.
    safety_bypass_relay = GroupAction(
        condition=UnlessCondition(safety),
        actions=[
            LogInfo(msg='[slam_nav] safety:=false -> relaying /cmd_vel straight to /cmd_vel_safe (no collision monitor)'),
            Node(package='topic_tools', executable='relay', name='cmd_vel_bypass_relay',
                 output='screen', arguments=[f'/{cmd_upstream}', '/cmd_vel_safe'],
                 parameters=[{'use_sim_time': True}]),
        ])

    # ── Mission Layer: Mission Server ──────────────────────────────────────
    mission_server = TimerAction(
        period=15.0,
        actions=[Node(
            package='rosnav_bot',
            executable='mission_server.py',
            name='mission_server',
            output='screen',
            parameters=[{'use_sim_time': True}],
        )]
    )

    # ── Frontier Explorer (SLAM mode only) ───────────────────────────────
    explorer_backend = _common.resolve_explorer(LaunchConfiguration('explorer').perform(context))
    actions = []
    if (use_slam or use_orbslam3 or use_openvins) and explore.perform(context).lower() in ('true', '1', 'yes'):
        if explorer_backend == 'builtin':
            explore_nodes = _common.explorer_nodes(
                'builtin', pkg_share, map_topic='/map',
                builtin_params={
                    'map_save_path': map_prefix,
                    'use_sim_time': True,
                    'frontier_detector': LaunchConfiguration('frontier_detector'),
                    'frontier_scorer': LaunchConfiguration('frontier_scorer'),
                    'learned_model_path': LaunchConfiguration('learned_model_path'),
                    'info_gain_weight': LaunchConfiguration('info_gain_weight'),
                    'potential_scale': LaunchConfiguration('potential_scale'),
                    'gain_scale': LaunchConfiguration('gain_scale'),
                    'min_frontier_size': LaunchConfiguration('min_frontier_size'),
                    'behavior_tree': LaunchConfiguration('explore_bt'),
                    'validate_on_costmap': LaunchConfiguration('validate_on_costmap'),
                    'costmap_max_cost': LaunchConfiguration('costmap_max_cost'),
                    'goal_pullback': LaunchConfiguration('goal_pullback'),
                    'frontier_clearance_radius': LaunchConfiguration('frontier_clearance_radius'),
                    'stuck_zone_radius': LaunchConfiguration('stuck_zone_radius'),
                    'revisit_avoid_radius': LaunchConfiguration('revisit_avoid_radius'),
                    'plateau_stop_s': LaunchConfiguration('plateau_stop_s'),
                    'blacklist_expiry_s': LaunchConfiguration('blacklist_expiry_s'),
                    'viewpoint_min_new_m2': LaunchConfiguration('viewpoint_min_new_m2'),
                    'viewpoint_max_candidates': LaunchConfiguration('viewpoint_max_candidates'),
                    'resume_session': resume_session,
                    'session_state_path': session_state_path,
                    'info_gain_mode': LaunchConfiguration('info_gain_mode'),
                    'info_gain_fov': LaunchConfiguration('info_gain_fov'),
                    'goal_yaw_mode': LaunchConfiguration('goal_yaw_mode'),
                    'track_blind_weight': LaunchConfiguration('track_blind_weight'),
                    'info_gain_max_depth': LaunchConfiguration('info_gain_max_depth'),
                    # rclpy can't type-infer an *empty* double-array
                    # override (raises InvalidParameterTypeException) — only
                    # pass this key when a real boundary was configured, so
                    # the node's own non-empty [0.0, 0.0] "disabled" default
                    # is used otherwise.
                    **({'exploration_boundary': exploration_boundary}
                       if exploration_boundary else {}),
                    # A car-like base cannot spin in place: goals closer than its minimum turning
                    # radius (0.66 m) stall for 20 s each and get blacklisted.
                    **({'min_goal_dist': 0.8, 'min_turning_radius': 0.66} if drive_type == 'ackermann' else {}),
                    # Ablation hook: arbitrary frontier_explorer params as JSON,
                    # e.g. explorer_params:='{"hysteresis_gain": 0.0}'. Applied last.
                    **_common.parse_param_overrides(
                        LaunchConfiguration('explorer_params').perform(context)),
                })
        else:
            explore_nodes = _common.explorer_nodes(explorer_backend, pkg_share, map_topic='/map')
        # Non-RTAB modes get a one-revolution bootstrap spin at 16s (13s long); the explorer must not
        # start until it is done or its first goal fights the spin and gets blacklisted.
        _explore_delay = 20.0 if slam_algo in ('vslam', 'multisensor', '3d') or explorer_backend == 'rrt_explore' else 35.0
        actions = [
            LogInfo(msg=f'[slam_nav] Auto-exploration ENABLED ({explorer_backend}). Starting in {_explore_delay:.0f}s...'),
            TimerAction(period=_explore_delay, actions=explore_nodes),
        ]
        if explorer_backend == 'rrt_explore':
            # rrt_explore reads map_frame_ from the first /map message
            # (rrt.cpp:631) before it will compute any goal, and with zero
            # initial motion /map never appeared in testing (2026-08-23:
            # 0 publishes over 40+s, node alive but idle). Husarion's
            # explore_lite tutorial documents the same class of bug
            # ("All frontiers traversed" / robot never starts) with the
            # same standard fix — spin briefly in place first — so this
            # bootstrap spin is applied here too.
            actions.append(TimerAction(period=8.0, actions=[
                LogInfo(msg='[slam_nav] rrt_explore bootstrap: spinning in place '
                             '~4s to seed early /map growth before rrt subscribes.'),
                # Gazebo's drive plugin holds the *last* commanded velocity
                # indefinitely (no deadman timeout) — `--times 40` alone
                # would leave the robot spinning forever once `ros2 topic
                # pub` exits. Chained in one shell so the explicit zero
                # command always follows the burst, regardless of timing.
                ExecuteProcess(
                    cmd=['bash', '-c',
                         "ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "
                         "'{angular: {z: 0.6}}' --rate 10 --times 40 && "
                         "ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "
                         "'{}' --once"],
                    output='screen',
                ),
            ]))
            # ROOT CAUSE FOUND (2026-08-26), the bootstrap spin above never
            # addressed it: rrt.cpp's explore() — the ONLY place that sets
            # map_frame_ (via map_data_available(), rrt.cpp:630-631) — is
            # never called at all until rrt_explore's own timer_main_ is
            # created, which only happens inside enable_exploration_callback
            # (rrt.cpp:576) upon receiving a std_msgs/Bool{data:true} on
            # this node's own "<node_name>/enable" topic (rrt.cpp:61) — i.e.
            # "<namespace>/rrt/enable" here. Nothing in this repo ever
            # published that message, so rrt_explore sat fully idle forever
            # regardless of whether /map had data (confirmed live: /map WAS
            # publishing at 1Hz the whole time, yet map_frame_ stayed empty
            # — "base_link to  transform is not available" with an empty
            # target_frame is the direct symptom). Fix: publish the enable
            # trigger once, shortly after the rrt node itself starts (it
            # launches at the period=20.0 TimerAction above).
            # slam_nav.launch.py calls _common.explorer_nodes() with no
            # `namespaces` kwarg, which resolves to the same synthetic
            # 'robot1' namespace as the rrt_explore Node itself
            # (_common.py's rrt_namespace = ns0 or 'robot1').
            actions.append(TimerAction(period=23.0, actions=[
                LogInfo(msg='[slam_nav] rrt_explore: publishing the required '
                             '/robot1/rrt/enable trigger (see comment above — '
                             'explore() never ran without this).'),
                ExecuteProcess(
                    cmd=['ros2', 'topic', 'pub',
                         '/robot1/rrt/enable', 'std_msgs/msg/Bool',
                         '{data: true}', '--once'],
                    output='screen',
                ),
            ]))
    if actions and use_slam and slam_algo in ('vslam', 'multisensor', '3d'):
        # RTAB-Map re-publishes /map only when the map changes; a parked robot never does, so the
        # explorer (started after the t=2s map) waits forever -> circle until a fresh /map appears.
        actions.append(TimerAction(period=26.0, actions=[  # after the explorer (starts at 20s)
            LogInfo(msg='[slam_nav] RTAB-Map mode: bootstrap motion until a fresh /map (see slam_bootstrap_motion.py)'),
            Node(package='rosnav_bot', executable='slam_bootstrap_motion.py',
                 name='slam_bootstrap_motion', output='screen',
                 parameters=[{'use_sim_time': True}]),
        ]))
    elif actions and use_slam:
        # explore_lite quits for good after "All frontiers traversed" when the first map is tiny
        # (cafe: 5 goals within 0.5 m of spawn, then exit) -> one spin first seeds bigger frontiers.
        actions.append(TimerAction(period=16.0, actions=[
            LogInfo(msg='[slam_nav] bootstrap: one in-place revolution to seed the initial map'),
            Node(package='rosnav_bot', executable='slam_bootstrap_motion.py',
                 name='slam_bootstrap_motion', output='screen',
                 parameters=[{'use_sim_time': True, 'spin_revolutions': 1.0}]),
        ]))
    frontier_node = GroupAction(actions=actions) if actions else LogInfo(msg='[slam_nav] Frontier explorer disabled.')
    cslam_group = (
        GroupAction(actions=_common.cslam_lidar_nodes(pkg_share))
        if run_cslam else LogInfo(msg='[slam_nav] C-SLAM disabled.'))

    # ── Lidar odometry sidecar (optional): KISS-ICP or RKO-LIO ────────────
    # Publishes /kiss/odometry or /rko_lio/odom only; never owns odom->base_link (the diff-drive EKF/wheel odom
    # stays authoritative), so it is safe to run next to Nav2 and is scored by localization_accuracy_bench.py.
    lidar_odom = LaunchConfiguration('lidar_odom').perform(context).strip().lower()
    if lidar_odom not in ('none', '') and lidar_type != '3d':
        print(f'[slam_nav] lidar_odom={lidar_odom} needs lidar_type:=3d — disabled')
        lidar_odom = 'none'
    if lidar_odom == 'kiss_icp':
        lidar_odom_group = GroupAction(actions=[
            LogInfo(msg='[slam_nav] lidar_odom=kiss_icp -> /kiss/odometry (publish_odom_tf:=false)'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('kiss_icp'), 'launch', 'odometry.launch.py')),
                launch_arguments={'topic': '/points', 'base_frame': 'base_link', 'publish_odom_tf': 'false',
                                  'visualize': 'false', 'use_sim_time': 'true'}.items())])
    elif lidar_odom == 'rko_lio':
        # rko_lio's launch file only reads param:=value from the command line (context.argv), so an
        # IncludeLaunchDescription silently drops every argument ("missing required parameter(s)"): run it as a process.
        # imu_frame/lidar_frame are left unset on purpose: rko_lio then reads the real frames (imu_link, laser_frame) from the
        # message headers + TF, so the true IMU/lidar extrinsics are used (forcing base_link ignored the mount offsets).
        rko_args = {'imu_topic': '/imu', 'lidar_topic': '/points', 'base_frame': 'base_link', 'odom_frame': 'rko_odom', 'autodetect': 'false', 'deskew': 'false',
                    'use_sim_time': 'true'}
        lidar_odom_group = GroupAction(actions=[
            LogInfo(msg='[slam_nav] lidar_odom=rko_lio -> /rko_lio/odom (own odom frame rko_odom, deskew off: sim cloud has no per-point time)'),
            ExecuteProcess(cmd=['ros2', 'launch', 'rko_lio', 'odometry.launch.py'] + [f'{k}:={v}' for k, v in rko_args.items()],
                           output='screen')])
    else:
        lidar_odom_group = LogInfo(msg='[slam_nav] lidar_odom disabled.')

    # ── Object Detection: YOLO (optional, off by default) ────────────────
    enable_yolo = LaunchConfiguration('enable_yolo')
    yolo_detector = GroupAction(
        condition=IfCondition(enable_yolo),
        actions=[
            LogInfo(msg='[slam_nav] YOLO object detection ENABLED (starting in 12s)…'),
            TimerAction(
                period=12.0,
                actions=[Node(
                    package='rosnav_bot',
                    executable='yolo_detector.py',
                    name='yolo_detector',
                    output='screen',
                    parameters=[{
                        'model_path': LaunchConfiguration('yolo_model'),
                        'confidence': LaunchConfiguration('yolo_confidence'),
                        'classes': LaunchConfiguration('yolo_classes'),
                        'use_sim_time': True,
                    }],
                )]
            ),
        ]
    )

    # ── GS semantic fusion (optional) ───────────────────────────────────────
    # Lifts yolo_detector.py's 2D detections into real 3D map-frame regions by
    # projecting the splat point cloud through the camera (see concepts.md
    # §29) — needs enable_yolo:=true for detections to fuse against.
    gs_semantic_npz = LaunchConfiguration('gs_semantic_npz').perform(context).strip()
    if gs_semantic_npz and not _common.truthy(enable_yolo_arg):
        print('[slam_nav] gs_semantic_npz set but enable_yolo is not true — '
              'gs_semantic_fusion has no detections to fuse, disabling')
        gs_semantic_npz = ''
    if gs_semantic_npz:
        gs_semantic_fusion = TimerAction(
            period=14.0,
            actions=[
                LogInfo(msg=f'[slam_nav] GS semantic fusion ENABLED — npz={gs_semantic_npz}'),
                Node(
                    package='rosnav_bot',
                    executable='gs_semantic_fusion.py',
                    name='gs_semantic_fusion',
                    output='screen',
                    parameters=[{
                        'npz_path': gs_semantic_npz,
                        'use_sim_time': True,
                    }],
                ),
            ],
        )
    else:
        gs_semantic_fusion = LogInfo(msg='[slam_nav] GS semantic fusion disabled (gs_semantic_npz not set).')

    if slam_debug_enabled and (use_slam or use_vslam_localize or use_orbslam3 or use_openvins):
        slam_debug_monitor = TimerAction(
            period=12.0,
            actions=[
                Node(
                    package='rosnav_bot',
                    executable='slam_debug_monitor.py',
                    name='slam_debug_monitor',
                    output='screen',
                    parameters=[{
                        'use_sim_time': True,
                        'report_period_sec': 2.0,
                        'window_sec': 20.0,
                    }],
                )
            ],
        )
    else:
        slam_debug_monitor = LogInfo(msg='[slam_nav] SLAM debug monitor disabled.')

    # ── slam_toolbox pose-graph autosave (continue a stalled/crashed run) ────
    posegraph_autosave = LaunchConfiguration('posegraph_autosave').perform(context).strip().lower() in ('true', '1')
    if posegraph_autosave and use_slam and slam_algo == '2d' and map_prefix:
        posegraph_autosave_group = TimerAction(
            period=30.0,
            actions=[
                LogInfo(msg=f'[slam_nav] pose-graph autosave ENABLED -> {map_prefix}_posegraph.* every 30s'),
                Node(package='rosnav_bot', executable='slam_posegraph_autosave.py',
                     name='slam_posegraph_autosave', output='screen',
                     parameters=[{'use_sim_time': True, 'path': f'{map_prefix}_posegraph',
                                  'period_sec': 30.0}]),
            ])
    else:
        posegraph_autosave_group = LogInfo(msg='[slam_nav] pose-graph autosave off (posegraph_autosave:=false, or not slam_algo:=2d).')

    # ── slam_toolbox hang watchdog ─────────────────────────────────────────
    slam_watchdog_on = LaunchConfiguration('slam_watchdog').perform(context).strip().lower() in ('true', '1')
    if slam_watchdog_on and use_slam and slam_algo == '2d' and slam_toolbox_mode in ('online_async', 'online_sync'):
        slam_watchdog = TimerAction(
            period=25.0,
            actions=[
                LogInfo(msg='[slam_nav] slam_stall_watchdog ENABLED — restarts slam_toolbox if map->odom goes stale'),
                Node(package='rosnav_bot', executable='slam_stall_watchdog.py',
                     name='slam_stall_watchdog', output='screen',
                     parameters=[{'use_sim_time': True,
                                  # reload the autosaved pose graph after a restart (keeps the map)
                                  'posegraph_path': f'{map_prefix}_posegraph'
                                  if (posegraph_autosave and map_prefix) else ''}]),
            ])
    else:
        slam_watchdog = LogInfo(msg='[slam_nav] slam_stall_watchdog off (slam_watchdog:=false, or not online slam_toolbox).')

    # ── Supervisor (diagnostics + safe self-healing) ───────────────────────
    if _common.truthy(LaunchConfiguration('supervisor').perform(context)):
        supervisor_node = TimerAction(period=25.0, actions=[
            LogInfo(msg='[slam_nav] rosnav_supervisor ENABLED - /diagnostics + costmap-clear self-heal; '
                        'watch with: ros2 run rosnav_bot rosnav_top.py'),
            Node(package='rosnav_bot', executable='rosnav_supervisor.py', name='rosnav_supervisor',
                 output='screen', parameters=[{'use_sim_time': True, 'robots': ['']}])])
    else:
        supervisor_node = LogInfo(msg='[slam_nav] supervisor disabled (supervisor:=false).')

    # ── TF-freeze watchdog ─────────────────────────────────────────────────
    # controller_server's map->odom view can freeze ("Transform data too old"), stalling the
    # robot and the map. Restart Nav2 via the lifecycle manager when that error floods /rosout.
    tf_watchdog_on = LaunchConfiguration('tf_watchdog').perform(context).strip().lower() in ('true', '1')
    if tf_watchdog_on:
        tf_watchdog = TimerAction(
            period=20.0,
            actions=[
                LogInfo(msg='[slam_nav] tf_freeze_watchdog ENABLED — restarts Nav2 if the controller TF freezes'),
                Node(package='rosnav_bot', executable='tf_freeze_watchdog.py',
                     name='tf_freeze_watchdog', output='screen',
                     parameters=[{'use_sim_time': True}]),
            ])
    else:
        tf_watchdog = LogInfo(msg='[slam_nav] tf_freeze_watchdog disabled (tf_watchdog:=false).')

    # ── Visual relocalization alongside AMCL (nav-on-map) ───────────────────
    # RTAB-Map localization (pose only, no TF) vs AMCL; fusion node re-seeds
    # AMCL via /initialpose when it is lost. See concepts.md visual relocalization.
    visual_reloc = LaunchConfiguration('visual_reloc').perform(context).strip().lower() in ('true', '1')
    if visual_reloc and not use_slam and not use_vslam_localize and not use_orbslam3 and not use_openvins:
        if not _common.package_available('rtabmap_slam'):
            print('[slam_nav] visual_reloc needs ros-humble-rtabmap-ros — disabled')
            visual_reloc = False
        elif not rtabmap_db or not os.path.isfile(rtabmap_db):
            print(f'[slam_nav] visual_reloc needs an existing rtabmap_db:=… (got "{rtabmap_db}") — disabled')
            visual_reloc = False
    else:
        visual_reloc = False
    if visual_reloc:
        visual_reloc_group = TimerAction(
            period=10.0,
            actions=[
                LogInfo(msg=f'[slam_nav] visual relocalization ENABLED — RTAB-Map pose-only from {rtabmap_db}, AMCL stays map->odom owner'),
                _common.rtabmap_vslam_node(
                    localization=True, database_path=rtabmap_db, publish_tf=False),
                Node(
                    package='rosnav_bot',
                    executable='visual_amcl_fusion.py',
                    name='visual_amcl_fusion',
                    output='screen',
                    parameters=[{'use_sim_time': True}],
                ),
            ],
        )
    else:
        visual_reloc_group = LogInfo(msg='[slam_nav] visual relocalization disabled (visual_reloc:=false or no rtabmap_db).')

    # ── Dynamic obstacles (optional) ───────────────────────────────────────
    dynamic_obstacles = int(LaunchConfiguration('dynamic_obstacles').perform(context).strip())
    dynamic_obstacle_actions = []
    if dynamic_obstacles > 0:
        do_x = float(LaunchConfiguration('dynamic_obstacle_x').perform(context).strip())
        do_y = float(LaunchConfiguration('dynamic_obstacle_y').perform(context).strip())
        do_axis = LaunchConfiguration('dynamic_obstacle_axis').perform(context).strip()
        do_amplitude = LaunchConfiguration('dynamic_obstacle_amplitude').perform(context).strip()
        do_speed = LaunchConfiguration('dynamic_obstacle_speed').perform(context).strip()
        dynamic_obstacle_actions.append(
            LogInfo(msg=f'[slam_nav] spawning {dynamic_obstacles} dynamic_obstacle(s) '
                        f'patrolling +-{do_amplitude}m along {do_axis} at {do_speed}m/s'))
        for i in range(dynamic_obstacles):
            do_name = f'dynamic_obstacle_{i + 1}'
            dynamic_obstacle_actions += [
                _common.spawn_dynamic_obstacle_node(
                    pkg_share, gazebo_world_name, do_name, do_x + i * 2.0, do_y, 0.3, 0.0),
                _common.dynamic_obstacle_bridge_node(do_name),
                TimerAction(
                    period=5.0,
                    actions=[_common.dynamic_obstacle_driver_node(do_name, do_axis, do_amplitude, do_speed)]),
            ]
    # Close the loop into Nav2: obstacle_tracker.py Kalman-tracks the
    # patrolling obstacle(s) from LaserScan, dynamic_obstacle_predictor.py
    # projects each track forward along its velocity and republishes a
    # KeepoutFilter mask (config/dynamic_obstacle_filter.yaml) so the
    # costmap already carries cost where the obstacle is about to be,
    # instead of only reacting once it's actually in the beam. See
    # concepts.md §26. Started after the obstacle(s) above (period=9.0
    # vs 5.0) so there's something to track from the first mask publish.
    dynobs_mode = LaunchConfiguration('dynobs_pipeline').perform(context).strip().lower()
    if dynamic_obstacles > 0 and dynobs_mode == 'none':
        dynobs_mode = 'cv'
    dynamic_obstacle_filter_params = os.path.join(
        pkg_share, 'config', 'dynamic_obstacle_filter.yaml')
    if dynobs_mode in ('cv', 'external'):
        dynamic_obstacle_actions.append(
            TimerAction(
                period=9.0,
                actions=[
                    Node(
                        package='rosnav_bot',
                        executable='obstacle_tracker.py',
                        name='obstacle_tracker',
                        output='screen',
                        parameters=[{'use_sim_time': True}],
                    ),
                    # 'external': an outside node (social_nav_node.py) publishes /dynobs/keepout_mask
                    *([] if dynobs_mode == 'external' else [Node(
                        package='rosnav_bot',
                        executable='dynamic_obstacle_predictor.py',
                        name='dynamic_obstacle_predictor',
                        output='screen',
                        parameters=[{'use_sim_time': True,
                                     'commit_side': _common.truthy(LaunchConfiguration('dynobs_commit_side').perform(context))}],
                    )]),
                    Node(
                        package='nav2_map_server',
                        executable='costmap_filter_info_server',
                        name='dynobs_costmap_filter_info_server',
                        output='screen',
                        parameters=[dynamic_obstacle_filter_params, {'use_sim_time': True}],
                    ),
                    Node(
                        package='nav2_lifecycle_manager',
                        executable='lifecycle_manager',
                        name='lifecycle_manager_dynobs',
                        output='screen',
                        parameters=[{
                            'use_sim_time': True,
                            'autostart': True,
                            'node_names': ['dynobs_costmap_filter_info_server'],
                        }],
                    ),
                ],
            )
        )

    # ── Nav2 Route Server (optional, route_graph:=<geojson|auto>) ───────────
    route_actions = []
    route_graph = LaunchConfiguration('route_graph').perform(context).strip()
    if route_graph:
        if route_graph == 'auto':
            route_graph = os.path.join(pkg_share, 'maps', f'route_{world_name}.geojson')
        if not os.path.isfile(route_graph):
            route_actions.append(LogInfo(msg=f'[slam_nav] route_graph {route_graph} not found - '
                                             'generate with scripts/map_to_route_graph.py; Route Server skipped'))
        else:
            route_actions += [
                LogInfo(msg=f'[slam_nav] Route Server ENABLED, graph={route_graph}'),
                Node(package='nav2_route', executable='route_server', name='route_server',
                     output='screen',
                     parameters=[os.path.join(pkg_share, 'config', 'route_server.yaml'),
                                 {'graph_filepath': route_graph, 'use_sim_time': True}]),
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_route', output='screen',
                     parameters=[{'use_sim_time': True, 'autostart': True,
                                  'node_names': ['route_server']}]),
            ]

    # Nav2 lifecycle bringup can abort on a lost get_state reply (DDS service-discovery race) and Nav2 has
    # no retry, leaving every server inactive. Retry RESET + STARTUP; never kill the manager (no respawn here).
    nav2_bringup_watchdog = TimerAction(period=20.0, actions=[
        LogInfo(msg='[slam_nav] nav2_bringup_watchdog ENABLED - retries Nav2 lifecycle bringup if it aborted '
                    '(grace 45s, max 4 retries)'),
        Node(package='rosnav_bot', executable='nav2_bringup_watchdog.py',
             name='nav2_bringup_watchdog', output='screen',
             parameters=[{'robots': [''], 'restart_manager': False, 'use_sim_time': True}]),
    ])

    if use_openvins:
        mode = 'OpenVINS+frontier' if actions else 'OpenVINS'
    elif use_orbslam3:
        mode = 'ORB-SLAM3+frontier' if actions else 'ORB-SLAM3'
    elif use_slam:
        mode = 'SLAM+frontier' if actions else 'SLAM'
    else:
        mode = f'nav-on-map ({os.path.basename(map_yaml)})'
    if run_cslam:
        mode += '+cslam'
    return [
        LogInfo(msg=f'[slam_nav.launch] mode={mode}, ROS_DISTRO={ROS_DISTRO}, controller={controller}, drive_type={drive_type}'),
        LogInfo(msg=f'[slam_nav.launch] slam_algo={slam_algo}, slam_toolbox_mode={slam_toolbox_mode}, localization_filter={localization_filter}'),
        LogInfo(msg=f'[slam_nav.launch] world={world_path}'),
        LogInfo(msg=f'[slam_nav.launch] gazebo_world={gazebo_runtime_world_path}'),
        LogInfo(msg=f'[slam_nav.launch] spawn_mode={spawn_mode}, robot_name={robot_entity_name}, '
                    f'spawn=({spawn_x}, {spawn_y}, {spawn_z}, yaw={spawn_yaw})'),
        LogInfo(msg=f'[slam_nav.launch] urdf={urdf_filename}, nav2_params={nav2_params_name}'),
        LogInfo(msg=f'[slam_nav.launch] octomap={octomap} (slam_algo=3d only; Grid/3D={"true" if octomap else "false"})'),
        LogInfo(msg=f'[slam_nav.launch] bridge={bridge_yaml}, lidar_type={lidar_type}, '
                    f'enable_rgbd={enable_rgbd}'),
        LogInfo(msg=f'[slam_nav.launch] odom->base_link TF: {localization_filter}_filter_node (wheel odom + IMU fused)'),
        LogInfo(msg=f'[slam_nav.launch] slam_debug={slam_debug_enabled}'),
        rsp,
        gazebo_server,
        gazebo_client,
        ros_gz_bridge,
        *extra_bridges,
        *gps_bridges,
        *global_cam_actions,
        *([points_to_scan] if points_to_scan is not None else []),
        *([depth_scan] if depth_scan is not None else []),
        *([feature_viz] if feature_viz is not None else []),
        *([trackability] if trackability is not None else []),
        *visual_health,
        *([click_goal] if click_goal is not None else []),
        *([map_jump_guard] if map_jump_guard is not None else []),
        *([terrain_trav] if terrain_trav is not None else []),
        *([cloud_filter] if cloud_filter is not None else []),
        *twist_filters,
        laser_filter,
        *([scan_quality_gate] if scan_quality_gate is not None else []),
        ekf_filter,
        *([ghost_clear] if ghost_clear is not None else []),
        spawn_robot,
        slam_or_localization,
        cslam_group,
        lidar_odom_group,
        nav2,
        nav2_bringup_watchdog,
        gs_keepout_group,
        gs_binary_group,
        LogInfo(msg=terrain_log),
        gs_speed_group,
        rviz2,
        collision_monitor,
        safety_bypass_relay,
        mission_server,
        frontier_node,
        yolo_detector,
        gs_semantic_fusion,
        slam_debug_monitor,
        tf_watchdog,
        supervisor_node,
        scan_cloud_node,
        slam_watchdog,
        posegraph_autosave_group,
        visual_reloc_group,
    ] + dynamic_obstacle_actions + route_actions


def generate_launch_description():
    pkg_share = get_package_share_directory('rosnav_bot')

    return LaunchDescription([
        DeclareLaunchArgument(
            'world_name',
            default_value='cafe',
            description='Gazebo world name in package worlds/ (cafe, hospital, '
                        'lake_house, aws_warehouse, tugbot_warehouse, …). Textured '
                        'Fuel worlds need: bash src/rosnav_bot/scripts/download_fuel_worlds.sh',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='',
            description='Optional full world path override (if set, world_name is ignored)',
        ),
        DeclareLaunchArgument('rviz', default_value='True', description='Launch RViz'),
        DeclareLaunchArgument('robot_name', default_value='diff_drive', description='Gazebo robot entity name'),
        DeclareLaunchArgument(
            name='spawn_mode',
            default_value='baked',
            description='Robot insertion mode: "baked" writes a temporary world with the '
                        'robot model already present before Gazebo starts, avoiding Gazebo '
                        'Sim dynamic-spawn sensor registration bugs; "dynamic" keeps the '
                        'old ros_gz_sim create-from-/robot_description path.'),
        DeclareLaunchArgument(
            name='enable_contacts', default_value='false',
            description='Add a contact sensor on the chassis and bridge it as /contacts '
                        '(ros_gz_interfaces/Contacts), for benchmark.py collision counting '
                        '(contacts_topic:=/contacts). Off by default: the normal robot model '
                        'and bridges are unchanged. Needs the world to load the contact system '
                        'plugin (cafe.world does).'),
        DeclareLaunchArgument(
            name='render_quality', default_value='off',
            description='"high": visual-only upgrade for stills and reels (shadows, sky, fill light, PBR materials; textured person '
                        'as the crossing mover). Collision, inertia and physics are never changed. Baked spawn_mode only; changes '
                        'camera images, not lidar. Off by default. See docs/RENDER_QUALITY.md; never run in Gazebo yet.'),
        DeclareLaunchArgument(
            name='enable_camera', default_value='false',
            description='Include the RGB camera sensor (used by aruco_dock.py, '
                        'yolo_detector.py, and RTAB-Map loop closure). Off by default '
                        'to save render cost — set true when you need docking or YOLO '
                        'object detection. Automatically forced true when slam_algo:=3d '
                        'or slam_algo:=vslam|multisensor / enable_rgbd:=true (RGB-D replaces RGB).'),
        DeclareLaunchArgument(
            name='goal_yaw_mode', default_value='identity',
            description='"identity" (default) or "best_view": send each exploration goal with the heading that looks at '
                        'the most unknown space (camera robots; pair with info_gain_mode:=fov info_gain_fov:=1.57).'),
        DeclareLaunchArgument(
            name='track_blind_weight', default_value='0.0',
            description='>0: penalise frontiers whose approach was visually blind, learned from /track_quality '
                        '(needs feature_viz:=true). Score units, try 3-10. 0 = off.'),
        DeclareLaunchArgument(
            name='feature_viz', default_value='false',
            description='Draw ORB features + frame-to-frame tracks + TRACKING OK/WEAK/LOST on the camera image '
                        '(topic /features_image). Forces the camera.'),
        DeclareLaunchArgument(
            name='feature_video', default_value='',
            description='feature_viz:=true only: also record /features_image to this mp4 path (ffmpeg).'),
        DeclareLaunchArgument(
            name='map_jump_guard', default_value='false',
            description='Warn and publish /map_jump_count + /map_jump_size when map->odom jumps (loop-closure / '
                        'relocalisation jump). Observer only; use it to drop stale map-frame targets.'),
        DeclareLaunchArgument(
            name='click_goal', default_value='false',
            description='Click a point in the camera image -> Nav2 goal there. Open `ros2 run rqt_image_view rqt_image_view`, '
                        'pick camera/image_raw, tick "publish mouse click" and left-click. Needs the RGB-D camera (forced on).'),
        DeclareLaunchArgument(
            name='visual_health', default_value='false',
            description='Default off, thresholds untuned. Runs tracking_lost_monitor + visual_health_map (visual health '
                        'speed mask on /gs/speed_filter_mask). Forces the camera. Shares /gs/speed_filter_mask with '
                        'camera_terrain_speed_mask, so do not run both.'),
        DeclareLaunchArgument(
            name='trackability', default_value='false',
            description='Learn where the camera loses visual features while driving and publish /trackability '
                        '(RViz grid) + /trackability_speed_limit. Forces the camera. Not yet wired into a Nav2 filter.'),
        DeclareLaunchArgument(
            name='scan_source', default_value='lidar',
            description='"lidar" (default) or "camera": build /scan from the depth camera (floor-aware, '
                        'depth_to_scan.py) so Nav2 + SLAM run with no lidar data. Forces the RGB-D camera. '
                        'Camera FOV is 90 deg, so expect more spin recoveries than with a 360 deg lidar.'),
        DeclareLaunchArgument(
            name='enable_rgbd', default_value='false',
            description='Use RGB-D camera (depth image + /camera/depth/points for '
                        'Nav2 VoxelLayer). Forced true for slam_algo:=vslam|multisensor.'),
        DeclareLaunchArgument(
            name='terrain_live_camera', default_value='false',
            description='Live camera-driven terrain SpeedFilter mask '
                        '(camera_terrain_speed_mask.py) instead of a static gs_speed_mask '
                        'file — forces enable_rgbd:=true and takes priority over '
                        'gs_speed_mask when both are set. Best-effort heuristic, see '
                        'concepts.md §37.'),
        # Maze default spawn moved away from origin so robot is immediately visible.
        DeclareLaunchArgument(
            name='spawn_x', default_value='auto',
            description="Spawn X. 'auto' picks a per-world verified-safe default (see "
                        "_WORLD_SPAWN_DEFAULTS); an explicit value always overrides it."),
        DeclareLaunchArgument(
            name='spawn_y', default_value='auto',
            description="Spawn Y. 'auto' picks a per-world verified-safe default."),
        DeclareLaunchArgument(
            name='spawn_z', default_value='auto',
            description="Spawn Z. 'auto' picks a per-world verified-safe default."),
        DeclareLaunchArgument(
            name='spawn_yaw', default_value='auto',
            description="Spawn yaw. 'auto' picks a per-world verified-safe default."),
        DeclareLaunchArgument(
            name='map_prefix',
            default_value='',
            description='Output prefix for map_saver_cli. If empty, uses ~/.ros/rosnav_maps/map_<world_name> (copy into src/rosnav_bot/maps/ to make it a ready-made map)'),
        DeclareLaunchArgument(
            name='map_override',
            default_value='',
            description='Explicit map yaml for nav-on-map mode (slam:=false), overriding the '
                        'auto-resolved maps/map_<world_name>.yaml. A gs_mask_from_splat.py '
                        'KeepoutFilter mask is already in this exact format, so this can seed '
                        'Nav2 with a GS-derived floor plan before any SLAM. See concepts.md §31.'),
        DeclareLaunchArgument(
            name='slam', default_value='true',
            description='true=live mapping (2d/3d/vslam), false=localize. With '
                        'slam_algo:=vslam and rtabmap_db set, false runs RTAB '
                        'localization + Nav2 (no AMCL). Otherwise AMCL on map yaml.'),
        DeclareLaunchArgument(
            name='rtabmap_db', default_value='',
            description='RTAB-Map SQLite path for slam_algo:=vslam. Mapping: optional '
                        'persist path (created if missing). Localization (slam:=false): '
                        'required existing .db.'),
        DeclareLaunchArgument(
            name='posegraph_autosave', default_value='false',
            description='slam_algo:=2d, OFF by default: save the slam_toolbox pose graph every 30 s to '
                        '(runs with it on froze far more often — see concepts.md; only needed for '
                        'the slam watchdog restore) '
                        '<map_prefix>_posegraph.{posegraph,data} so a stalled/crashed run can be '
                        'continued (see scripts/slam_posegraph_autosave.py).'),
        DeclareLaunchArgument(
            name='slam_watchdog', default_value='true',
            description='slam_algo:=2d (online_async/sync): restart slam_toolbox when map->odom goes '
                        'stale (it hangs ~30 s in on some runs). See scripts/slam_stall_watchdog.py.'),
        DeclareLaunchArgument(
            name='global_scan', default_value='false',
            description='true = keep the LaserScan source in the GLOBAL costmap obstacle layer. Default false drops it: '
                        'planner_server\'s robot pose froze with it (plans started at a stale pose, DWB pruned them to '
                        '0 poses; concepts.md 9.10). Verified live 2026-11-18 maze: 0/472 bad plans vs 168/316.'),
        DeclareLaunchArgument(
            name='local_scan_cloud', default_value='true',
            description='Feed the local costmap an odom-frame cloud from scripts/scan_to_odom_cloud.py '
                        'instead of /scan. Avoids the LaserScan tf MessageFilter in controller_server, '
                        'which triggered the map->odom freeze (cafe: freeze at 35-262 s without it, none '
                        'in 850 s with it). Set false to read /scan directly. Single-robot slam_nav only (not multi_robot).'),
        DeclareLaunchArgument(
            name='tf_relay', default_value='false',
            description='EXPERIMENTAL: remap Nav2 onto /tf_nav,/tf_static_nav fed by scripts/tf_relay.py '
                        '(slam / vslam / orbslam3 modes) to test the controller map->odom freeze.'),
        DeclareLaunchArgument(
            name='tf_relay_restamp', default_value='false',
            description='tf_relay:=true only: re-publish map->odom at 20 Hz with fresh monotonic stamps.'),
        DeclareLaunchArgument(
            name='tf_relay_drop', default_value='',
            description='tf_relay:=true only: regex of child frames NOT forwarded to Nav2 (e.g. wheel|caster).'),
        DeclareLaunchArgument(
            name='max_speed', default_value='0',
            description='>0 overrides the local controller forward speed caps (m/s). Default configs cap at '
                        '0.15 m/s; the social-nav benchmark uses 0.5 so the robot can cross the room.'),
        DeclareLaunchArgument(
            name='dwb_footprint', default_value='false',
            description='true: DWB checks the whole robot footprint (ObstacleFootprint critic), not just the centre.'),
        DeclareLaunchArgument(
            name='profile', default_value='full', choices=['full', 'lite'],
            description='lite = Raspberry-Pi-class Nav2: caps controller/costmap/planner rates and turns on '
                        'use_composition (idea from EasyNav). Measure the saving with resource_bench.py.'),
        DeclareLaunchArgument(
            name='supervisor', default_value='false',
            description='true = run rosnav_supervisor.py: continuous diagnostics on /diagnostics and safe '
                        'self-healing (clears costmaps on a persistently stale map->odom). View: rosnav_top.py.'),
        DeclareLaunchArgument(
            name='tf_watchdog', default_value='false',
            description='EXPERIMENTAL, off by default: restart Nav2 via the lifecycle manager on a '
                        'frozen controller map->odom view. It cannot see the error (not in /rosout) and a '
                        'manual RESET deadlocked in planner_server cleanup in testing. '
                        'See scripts/tf_freeze_watchdog.py.'),
        DeclareLaunchArgument(
            name='visual_reloc', default_value='false',
            description='Nav-on-map (slam:=false): also run RTAB-Map localization (pose only, '
                        'needs rtabmap_db:=) and re-seed AMCL from it when AMCL is lost.'),
        DeclareLaunchArgument(
            name='planner', default_value='navfn',
            description='Nav2 global planner: navfn (A*, default), navfn_dijkstra, smac2d, thetastar.'),
        DeclareLaunchArgument(
            name='vslam_features', default_value='default',
            description='RTAB-Map visual feature extractor for slam_algo:=vslam/multisensor: '
                        'default (RTAB-Map default GFTT/BRIEF), orb, gftt_orb, sift, surf, '
                        'gftt_brief, gftt_freak, fast_brief, fast_freak, superpoint '
                        '(needs an RTAB-Map built with libtorch; the apt build is not).'),
        DeclareLaunchArgument(
            name='vslam_variant', default_value='auto',
            description='slam_algo:=vslam tuning: A baseline RGB-D, B +planar constraint/faster '
                        'updates, C +lidar grid & visual+ICP, E B+denoise/range 4, F E+height filter, H F with range 6 + looser filters (lidar-mode default: clean grid, full coverage). S = H with the occupancy grid built from /scan (use with scan_source:=camera). See scripts/benchmark_vslam_variants.sh'),
        DeclareLaunchArgument(
            name='explore', default_value='false',
            description='Auto-start frontier explorer (only valid when slam:=true)'),
        DeclareLaunchArgument(
            name='explorer', default_value='builtin',
            description='Exploration backend when explore:=true: builtin (rosnav WFD/utility, '
                        'default — in cafe testing 2026-10-11 it left the spawn pocket and mapped '
                        '~50k cells where explore_lite gave up with "All frontiers traversed" at '
                        '1.2k; it can still wedge on recovery-behavior collisions, so watch the '
                        'first runs), explore_lite (m-explore-ros2; previously the default, '
                        'reliable headless on some worlds but quits early near the cafe spawn), '
                        'frontier (frontier_exploration_ros2 MRTSP), or rrt (rrt_explore, '
                        'multi-robot only; rrt.cpp get_ros_parameters() does not support '
                        'single-robot/no-namespace). Falls back to builtin if a package is not built.'),
        DeclareLaunchArgument(
            name='frontier_detector', default_value='wfd',
            description='Frontier detector: wfd (reachable wavefront), classic, or rrt (sampling-based)'),
        DeclareLaunchArgument(
            name='frontier_scorer', default_value='utility',
            description='Frontier scorer: utility (size/distance tradeoff), weighted, nearest, '
                        'viewpoint (ray-cast coverage + visit order), '
                        'or learned (trained NN, needs learned_model_path — see concepts.md, '
                        'scripts/train_frontier_ppo.py)'),
        DeclareLaunchArgument(
            name='learned_model_path', default_value='',
            description='Path to a .pt checkpoint from train_frontier_ppo.py, used only when '
                        'frontier_scorer:=learned (explorer:=builtin only).'),
        DeclareLaunchArgument(
            name='info_gain_weight', default_value='3.0',
            description='Weighted scorer information-gain reward'),
        DeclareLaunchArgument(
            name='potential_scale', default_value='3.0',
            description='Utility scorer distance penalty'),
        DeclareLaunchArgument(
            name='min_frontier_size', default_value='5',
            description='explorer:=builtin: ignore frontiers narrower than this many cells (0.05 m each). '
                        'Default 5 = 0.25 m. A frontier narrower than the robot (~0.5 m = 10+ cells) is a '
                        'lidar ray leak, not a passable opening; in the house the explorer burned all its '
                        'goals on such slits. Try 12 (0.6 m).'),
        DeclareLaunchArgument(
            name='gain_scale', default_value='1.0',
            description='Utility scorer frontier-size reward'),
        DeclareLaunchArgument(
            name='explore_bt', default_value='explore_nav',
            description='BT XML stem or path passed as NavigateToPose.behavior_tree'),
        DeclareLaunchArgument(
            name='validate_on_costmap', default_value='true',
            description='Reject frontier goals in inflated/lethal Nav2 costmap cells'),
        DeclareLaunchArgument(
            name='costmap_max_cost', default_value='1',
            description='Reject costmap OccupancyGrid values >= this (0=free only; '
                        'inflation is 1-98, inscribed 99, lethal 100)'),
        DeclareLaunchArgument(
            name='goal_pullback', default_value='0.55',
            description='Stand back from unknown frontier edge into free space (m). '
                        'Should be >= global inflation_radius (0.5)'),
        DeclareLaunchArgument(
            name='plateau_stop_s', default_value='0.0',
            description='Declare exploration complete when the mapped area grew under 3 m2 in this many seconds; 0 = off.'),
        DeclareLaunchArgument(
            name='blacklist_expiry_s', default_value='0.0',
            description='Let blacklisted frontiers be retried after this many seconds; 0 = until all else is done.'),
        DeclareLaunchArgument(
            name='revisit_avoid_radius', default_value='0.0',
            description='Prefer goals farther than this (m) from places already visited; 0 = off.'),
        DeclareLaunchArgument(
            name='viewpoint_max_candidates', default_value='80',
            description='frontier_scorer:=viewpoint compares at most this many frontiers, largest first.'),
        DeclareLaunchArgument(
            name='viewpoint_min_new_m2', default_value='0.2',
            description='frontier_scorer:=viewpoint ignores goals that would newly reveal less than this.'),
        DeclareLaunchArgument(
            name='stuck_zone_radius', default_value='0.0',
            description='Avoid goals this close (m) to where the robot recently got stuck, and back up '
                        'further on repeats; 0 = off (explorer:=builtin only).'),
        DeclareLaunchArgument(
            name='frontier_clearance_radius', default_value='0.70',
            description='Min clearance from occupied cells for frontier goals (m)'),
        DeclareLaunchArgument(
            name='exploration_boundary', default_value='',
            description='Comma-separated "x1,y1,x2,y2,..." polygon (map frame) bounding '
                        'where builtin explorer frontiers are allowed. Empty = unbounded. '
                        '(builtin explorer only)'),
        DeclareLaunchArgument(
            name='resume_session', default_value='false',
            description='Resume the builtin explorer\'s visited-frontier checkpoint from '
                        '<map_prefix>_session.json instead of starting fresh. The checkpoint '
                        'is written automatically whenever map_prefix/map_save_path is set. '
                        '(builtin explorer only)'),
        DeclareLaunchArgument(
            name='explorer_params', default_value='',
            description='JSON dict of extra frontier_explorer parameter overrides '
                        '(ablations), e.g. \'{"hysteresis_gain": 0.0}\'. Builtin explorer only.'),
        DeclareLaunchArgument(
            name='info_gain_mode', default_value='ring',
            description='weighted/utility scorer info-gain estimate: "ring" (default, '
                        'unchanged) fixed-radius unknown-cell count around the whole cluster, '
                        'or "fov" a depth/angle-limited sensor cone cast from the goal cell '
                        'along the approach heading, stopping at occlusions. (builtin explorer only)'),
        DeclareLaunchArgument(
            name='info_gain_fov', default_value='1.04',
            description='info_gain_mode:=fov sensor cone width (radians, default ~60deg)'),
        DeclareLaunchArgument(
            name='info_gain_max_depth', default_value='2.0',
            description='info_gain_mode:=fov sensor cone depth (m)'),
        DeclareLaunchArgument(
            name='route_graph', default_value='',
            description="Nav2 Route Server graph: path to GeoJSON, or 'auto' for maps/route_<world>.geojson. "
                        'Empty = off. Generate with scripts/map_to_route_graph.py'),
        DeclareLaunchArgument(
            name='safety', default_value='true',
            description='Launch collision monitor safety layer'),
        DeclareLaunchArgument(
            name='enable_yolo', default_value='false',
            description='Launch the pluggable yolo_detector.py object-detection node on '
                        'the robot camera. Off by default; requires `pip install ultralytics`.'),
        DeclareLaunchArgument(
            name='yolo_model', default_value='yolov8n.pt',
            description='Ultralytics model name/path for yolo_detector.py (enable_yolo:=true only).'),
        DeclareLaunchArgument(
            name='yolo_confidence', default_value='0.5',
            description='YOLO detection confidence threshold (enable_yolo:=true only).'),
        DeclareLaunchArgument(
            name='yolo_classes', default_value='',
            description='Comma-separated class-name allow-list for YOLO (e.g. "person,chair"). '
                        'Empty = all classes (enable_yolo:=true only).'),
        DeclareLaunchArgument(
            name='headless', default_value='false',
            description='Skip Gazebo GUI and RViz (server + nav only)'),
        DeclareLaunchArgument(
            name='global_cam', default_value='false',
            description='Bake/spawn a static 3/4 overview camera aimed at the robot '
                        'spawn and bridge it to /global_cam/image (+ /global_cam/camera_info). '
                        'For recording AMR demos; off by default (extra render cost).'),
        DeclareLaunchArgument(
            name='controller', default_value='dwb',
            description='Local controller: "dwb" (default, trajectory rollout), "mppi" '
                        '(nav2_mppi_controller, sampling-based optimization/MPC), or "rpp" '
                        '(nav2_regulated_pure_pursuit_controller, carrot-chasing pursuit), or "mpc" '
                        '(scripts/mpc_controller.py, true NLP MPC; SLAM/VSLAM modes only), or "lqr" (same node, LQR tracker), '
                        'or "ttc" (same node, time-to-collision sampling controller, also on a prebuilt map; never run), '
                        '"rotation_shim" (rotate-in-place then RPP) or "graceful" (smooth-curvature). '
                        'Humble only — ignored on Jazzy, which defaults to MPPI.'),
        DeclareLaunchArgument(
            name='drive_type',
            default_value='diff',
            description='Drive base: "diff" (default), "mecanum" (holonomic, 4 driven wheels), or "ackermann" (car-like front steering). Ackermann always uses MPPI params.'),
        DeclareLaunchArgument(
            name='lane_keep', default_value='false',
            description='Ackermann/corridor: lane_keeping.py between /cmd_vel and the collision monitor. Off by default.'),
        DeclareLaunchArgument(
            name='adas', default_value='false',
            description='Ackermann: adas_acc.py (time-gap follow + emergency brake) on the cmd_vel chain. Off by default.'),
        DeclareLaunchArgument(
            name='robot_model',
            default_value='custom',
            description='Chassis visual skin: "custom" (default, this repo\'s own simple box '
                        'chassis), "mir100" (MiR100-shaped mesh, vendored from DFKI-NI/mir_robot), '
                        'or "husky" (Clearpath Husky A200-shaped mesh, vendored from '
                        'husky_description) — all scaled to the same footprint/wheelbase, visual '
                        'only, same physics/nav2 tuning. mir100/husky only supported with '
                        'drive_type:=diff.'),
        DeclareLaunchArgument(
            name='ground_segment',
            default_value='false',
            description='lidar_type:=3d only: build /scan from points sitting above the LOCAL '
                        'ground (per-cell lowest point) instead of a fixed height band — '
                        'stops slopes on rough terrain reading as walls.'),
        DeclareLaunchArgument(
            name='cloud_filter',
            default_value='false',
            description='lidar_type:=3d only: run pointcloud_filter.py (/points -> /points_filtered: crop, '
                        'sensor-frame ground removal, 10 cm voxel grid) and feed RTAB-Map\'s scan_cloud from it. '
                        'Costmaps and the 2D scan projection keep using /points. Default off.'),
        DeclareLaunchArgument(
            name='scan_gate',
            default_value='true',
            description='Insert scan_quality_gate between laser_filters and /scan — '
                        'rejects malformed LaserScans (empty frame, broken angles, '
                        'too few valid beams, stamp jumps) so SLAM never sees them. '
                        'Chain: scan_raw → laser_filters → scan_pre → gate → scan.'),
        DeclareLaunchArgument(
            name='slam_debug',
            default_value='false',
            description='Launch slam_debug_monitor.py for live map->odom oscillation, '
                        'map-growth, odom, and scan diagnostics.'),
        DeclareLaunchArgument(
            name='lidar_type',
            default_value='2d',
            description='"2d" (default, LaserScan on /scan) or "3d" (16-channel PointCloud2 on '
                        '/points, gpu_lidar). Only supported for drive_type:=diff.'),
        DeclareLaunchArgument(
            name='lidar_odom', default_value='none',
            description='"none" | "kiss_icp" | "rko_lio": run a lidar(-inertial) odometry sidecar (needs lidar_type:=3d). '
                        'Publishes /kiss/odometry or /rko_lio/odom only; does not replace odom->base_link.'),
        DeclareLaunchArgument(
            name='lidar3d_height', default_value='0.25',
            description='3D lidar mount height (m), lidar_type:=3d only. Needs >=0.10m '
                        'clearance above the chassis top (z=0.15) to avoid self-hits.'),
        DeclareLaunchArgument(
            name='lidar3d_vfov_deg', default_value='10',
            description='3D lidar vertical half-angle in degrees (+/-), lidar_type:=3d only.'),
        DeclareLaunchArgument(
            name='octomap', default_value='false',
            description='slam_algo:=3d|vslam|multisensor. true sets RTAB-Map Grid/3D:=true so '
                        '/octomap_binary and /octomap_full actually populate (a full 3D '
                        'voxel map), on top of the same 2D /map Nav2 always gets.'),
        DeclareLaunchArgument(
            name='slam_algo', default_value='2d',
            description='"2d" (slam_toolbox), "cartographer" (Cartographer 2D+IMU), '
                        '"3d" (RTAB-Map lidar), "vslam" (RTAB-Map RGB-D), '
                        '"multisensor" (RTAB-Map RGB-D+lidar), "cslam" (Swarm-SLAM), '
                        '"openvins" (MSCKF visual-inertial odometry, needs RGB + /imu — starts only '
                        'openvins_pose_bridge.py; the tracker is a separate GPLv3 container, '
                        '`docker compose up openvins`, see docker/openvins/README.md), or '
                        '"orbslam3" (feature-based VSLAM — starts only this repo\'s '
                        'orb_slam3_occupancy_bridge.py; the ORB-SLAM3 tracker itself is a '
                        'separate container you start yourself, `docker compose up orb_slam3` '
                        'or docker/orb_slam3/build_bare_metal.sh — see docker/orb_slam3/README.md). '
                        'cslam/3d need lidar_type:=3d; cartographer needs '
                        'ros-humble-cartographer-ros; cslam needs link_third_party.sh --cslam. '
                        'For a same-algorithm mode comparison instead, see slam_toolbox_mode (slam_algo:=2d only).'),
        DeclareLaunchArgument(
            name='slam_toolbox_mode', default_value='online_async',
            description='slam_toolbox run mode, slam_algo:=2d only: "online_async" (default, '
                        'non-blocking, drops scans under load), "online_sync" (blocking, '
                        'processes every scan — slower but no dropped scans), or "lifelong" '
                        '(online_async + long-term memory/eviction for revisited areas). '
                        'Ignored for other slam_algo values.'),
        DeclareLaunchArgument(
            name='slam_params_file', default_value='',
            description='Optional slam_toolbox params override. Accepts an absolute/relative '
                        'path, a config filename, or a bare config stem (e.g. '
                        'mapper_params_lifelong). Empty uses the slam_toolbox_mode default '
                        'params.'),
        DeclareLaunchArgument(
            name='localization_filter', default_value='ekf',
            description='robot_localization filter fusing wheel odom + IMU for odom->base_link: '
                        '"ekf" (default, EKF) or "ukf" (unscented, sigma-point) — same fusion '
                        'config (config/ekf.yaml vs config/ukf.yaml), useful for a benchmark.py '
                        'mode:=accuracy comparison.'),
        DeclareLaunchArgument(
            'dynamic_obstacles', default_value='0',
            description='Number of patrolling dynamic_obstacle models to spawn '
                        '(see models/dynamic_obstacle) for testing Nav2 dynamic-obstacle '
                        'avoidance and obstacle_tracker.py'),
        DeclareLaunchArgument(
            'dynobs_commit_side', default_value='false',
            description='With dynobs_pipeline:=cv: for a mover walking at the robot, pick a side and close the other '
                        'side in the keepout mask (commit_side in dynamic_obstacle_predictor.py, '
                        'docs/COMMIT_SIDE_PROPOSAL.md). Off by default; a hypothesis, not run in Gazebo.'),
        DeclareLaunchArgument(
            'dynobs_pipeline', default_value='none',
            description='none | cv | external. Run obstacle_tracker + the dynobs KeepoutFilter without '
                        'spawning patrol obstacles (e.g. with social_force_peds.py pedestrians). '
                        'cv = built-in constant-velocity mask predictor; external = you publish '
                        '/dynobs/keepout_mask (social_nav_node.py -p mask_topic:=/dynobs/keepout_mask).'),
        DeclareLaunchArgument(
            'dynamic_obstacle_x', default_value='2.0',
            description='Base x position for spawned dynamic obstacles (spaced 2m apart along x)'),
        DeclareLaunchArgument(
            'dynamic_obstacle_y', default_value='0.0',
            description='Base y position for spawned dynamic obstacles'),
        DeclareLaunchArgument(
            'dynamic_obstacle_axis', default_value='y_axis',
            description='Patrol axis for dynamic obstacles: x_axis or y_axis '
                        '(not the bare letters x/y — those YAML-parse as booleans)'),
        DeclareLaunchArgument(
            'dynamic_obstacle_amplitude', default_value='3.0',
            description='Dynamic obstacle patrol half-length in metres'),
        DeclareLaunchArgument(
            'dynamic_obstacle_speed', default_value='0.4',
            description='Dynamic obstacle patrol speed in m/s'),
        DeclareLaunchArgument(
            'gs_semantic_npz', default_value='',
            description='Path to a splat_points.npz (from gs_splat_to_pointcloud.py) for '
                        'gs_semantic_fusion.py to project YOLO detections against for 3D '
                        'semantic markers. Requires enable_yolo:=true. Empty (default) = '
                        'disabled. See concepts.md §29.'),
        DeclareLaunchArgument(
            'gs_keepout_mask', default_value='',
            description='Path to a Nav2 costmap-filter-mask yaml produced by '
                        'scripts/gs_mask_from_splat.py (Gaussian-Splat-derived keepout '
                        'zones). Empty (default) = disabled, no extra nodes started. '
                        'See concepts.md §28.'),
        DeclareLaunchArgument(
            'gs_speed_mask', default_value='',
            description='Path to a Nav2 costmap-filter-mask yaml produced by '
                        'scripts/gs_speed_mask_from_splat.py (Gaussian-Splat density-graded '
                        'slow zones, distinct from the binary gs_keepout_mask). Empty '
                        '(default) = disabled. See concepts.md §30.'),
        DeclareLaunchArgument(
            'terrain_cost', default_value='',
            description='Terrain .ply (map frame): build layered cost masks with '
                        'scripts/ply_to_layered_costmap.py and use them as gs_speed_mask / '
                        'gs_keepout_mask. Empty (default) = disabled. See concepts.md §48.'),
        DeclareLaunchArgument(
            'gs_privacy_mask', default_value='',
            description='Path to a Nav2 costmap-filter-mask yaml produced by '
                        'scripts/gen_privacy_zone_mask.py (BinaryFilter zone — flips a bool '
                        'on privacy_zone_state instead of KeepoutFilter/SpeedFilter grading; '
                        'yolo_detector.py mutes inference while inside it). Empty '
                        '(default) = disabled. See concepts.md §38.'),
        OpaqueFunction(function=_build_runtime_actions, args=[pkg_share]),
    ])
