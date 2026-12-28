#!/usr/bin/env python3
"""
multi_robot.launch.py  —  Scalable multi-robot navigation in Gazebo.

Architecture
────────────
• Fleet size and spawn layout are launch parameters. Use robot_count/layout
  for generated fleets, or robots_json for exact custom poses.

• When explore:=true (default, slam_mode:=single):
    - A single SLAM Toolbox instance (driven by robot1) builds the shared /map.
    - robot1 uses SLAM for localisation (no AMCL needed).
    - All other robots localise on that map via their own AMCL node.
    - A single frontier_coordinator assigns unique frontiers to each robot —
      no two robots ever target the same unexplored area.
    - Map is auto-saved when exploration finishes.

• When explore:=true slam_mode:=multi:
    - Every robot runs its own slam_toolbox with a private <ns>/map frame
      (avoids map→odom TF fights).
    - Static map→<ns>/map TFs use known spawn offsets vs robot1.
    - map_merge_known stitches /robotN/map grids into /map_merged in world
      coordinates (occupied wins; survives grid growth/re-origin).
    - Nav2 + frontier_coordinator consume /map_merged.

• When explore:=false:
    - A static map_server publishes a pre-built map.
    - Every robot runs its own AMCL for localisation.

• Nav2 params use a single template file (nav2_multirobot_params.yaml).
  The placeholder ROBOT_NS is substituted at launch — no per-robot YAML files.

Usage
─────
  # SLAM + frontier exploration in hospital (default)
  ros2 launch rosnav_bot multi_robot.launch.py

  # Pre-built map mode
  ros2 launch rosnav_bot multi_robot.launch.py explore:=false

  # Different world
  ros2 launch rosnav_bot multi_robot.launch.py world:=obstacles

  # Fuse non-SLAM robots' scans into /map_fused (opt-in; SLAM/AMCL untouched)
  ros2 launch rosnav_bot multi_robot.launch.py merge_scans:=true

  # Experimental: every robot runs SLAM and maps are merged
  ros2 launch rosnav_bot multi_robot.launch.py slam_mode:=multi

  # Every robot runs RTAB-Map 3D lidar SLAM instead of slam_toolbox
  # (needs lidar_type:=3d) — merges the same way, via /{ns}/map OccupancyGrids
  ros2 launch rosnav_bot multi_robot.launch.py slam_mode:=multi lidar_type:=3d slam_algo:=3d

  # Per-robot RGB-D visual SLAM (textured world; optional db prefix)
  ros2 launch rosnav_bot multi_robot.launch.py slam_mode:=multi slam_algo:=vslam \\
    world:=cafe rtabmap_db:=src/rosnav_bot/maps/rtabmap_cafe

  # Swap frontier plugins without editing code
  ros2 launch rosnav_bot multi_robot.launch.py frontier_detector:=wfd frontier_scorer:=utility

  # Third-party explorers (after scripts/link_third_party.sh + colcon build)
  ros2 launch rosnav_bot multi_robot.launch.py explore:=true explorer:=explore_lite
  ros2 launch rosnav_bot multi_robot.launch.py explore:=true explorer:=frontier
  ros2 launch rosnav_bot multi_robot.launch.py explore:=true explorer:=rrt

  # Swarm-SLAM C-SLAM on top of per-robot RTAB-Map (needs cslam built)
  ros2 launch rosnav_bot multi_robot.launch.py slam_mode:=multi lidar_type:=3d slam_algo:=cslam

  # Spawn more robots without editing this file
  ros2 launch rosnav_bot multi_robot.launch.py robot_count:=4 robot_layout:=grid

  # Fleet of mecanum (holonomic) robots instead of diff-drive
  ros2 launch rosnav_bot multi_robot.launch.py drive_type:=mecanum

  # Same drive_type/controller options as slam_nav.launch.py (single robot),
  # applied fleet-wide — diff keeps its hand-tuned fleet nav2 params; mecanum/
  # ackermann reuse and namespace the single-robot nav2_params_*.yaml.
  ros2 launch rosnav_bot multi_robot.launch.py drive_type:=ackermann

  # Send a nav goal to a specific robot
  ros2 action send_goal /robot1/navigate_to_pose nav2_msgs/action/NavigateToPose \\
    "{pose: {header: {frame_id: map}, pose: {position: {x: 3.0, y: 1.0}}}}"
"""

import os
import sys
import tempfile
import json
import math
import yaml
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import _common  # noqa: E402  (shared with slam_nav.launch.py)

ROS_DISTRO = _common.ROS_DISTRO
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    LogInfo, OpaqueFunction, TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# ──────────────────────────────────────────────────────────────────────────────
# Helpers
# ──────────────────────────────────────────────────────────────────────────────
_truthy = _common.truthy


def _resolve_robots(
    robot_count: int,
    robot_layout: str,
    spawn_x: float,
    spawn_y: float,
    spawn_z: float,
    spawn_yaw: float,
    spawn_spacing: float,
    robots_json: str,
) -> list[dict]:
    if robots_json:
        robots = json.loads(robots_json)
        if not isinstance(robots, list) or not robots:
            raise ValueError('robots_json must be a non-empty JSON list')
        return [_normalise_robot(r, i) for i, r in enumerate(robots)]

    if robot_count < 1:
        raise ValueError('robot_count must be >= 1')

    layout = robot_layout.strip().lower()
    if layout not in ('line', 'grid', 'circle'):
        raise ValueError('robot_layout must be one of: line, grid, circle')

    robots = []
    cols = max(1, math.ceil(math.sqrt(robot_count)))
    radius = max(spawn_spacing, robot_count * spawn_spacing / (2.0 * math.pi))

    for i in range(robot_count):
        if layout == 'line':
            x = spawn_x + i * spawn_spacing
            y = spawn_y
        elif layout == 'grid':
            row, col = divmod(i, cols)
            x = spawn_x + col * spawn_spacing
            y = spawn_y + row * spawn_spacing
        else:
            angle = 2.0 * math.pi * i / robot_count
            x = spawn_x + radius * math.cos(angle)
            y = spawn_y + radius * math.sin(angle)
        robots.append({
            'name': f'robot{i + 1}',
            'x': f'{x:.3f}',
            'y': f'{y:.3f}',
            'z': f'{spawn_z:.3f}',
            'yaw': f'{spawn_yaw:.3f}',
        })
    return robots


def _normalise_robot(robot: dict, idx: int) -> dict:
    required = ('x', 'y')
    for key in required:
        if key not in robot:
            raise ValueError(f'robots_json[{idx}] missing {key!r}')
    return {
        'name': str(robot.get('name', f'robot{idx + 1}')),
        'x': str(robot['x']),
        'y': str(robot['y']),
        'z': str(robot.get('z', 0.3)),
        'yaw': str(robot.get('yaw', 0.0)),
        # Optional per-robot overrides (empty = use the fleet-wide launch arg).
        'drive_type': str(robot.get('drive_type', '')).strip().lower(),
        'controller': str(robot.get('controller', '')).strip().lower(),
        'robot_model': str(robot.get('robot_model', '')).strip().lower(),
    }


_DRIVE_TYPES = ('diff', 'mecanum', 'ackermann')


def _robot_profile(robot: dict, pkg_share: str, fleet_drive: str,
                   fleet_controller: str, fleet_model: str) -> dict:
    """Resolve one robot's drive_type/controller/URDF/nav2 template.

    Per-robot keys from robots_json win over the fleet-wide launch args, so a
    fleet can mix diff / mecanum / ackermann robots.
    """
    drive = robot.get('drive_type') or fleet_drive
    if drive not in _DRIVE_TYPES:
        raise ValueError(
            f"robot {robot.get('name')!r}: drive_type must be one of {_DRIVE_TYPES}, got {drive!r}")
    controller = robot.get('controller') or fleet_controller
    model = robot.get('robot_model') or fleet_model
    return {
        'drive_type': drive,
        'controller': controller,
        'urdf': _common.urdf_filename_for(drive, model),
        'template': _multirobot_template_yaml(pkg_share, controller, drive),
    }


def _world_obstacles(world_path: str) -> list[dict]:
    try:
        root = ET.parse(os.path.expanduser(world_path)).getroot()
    except (ET.ParseError, OSError):
        return []

    obstacles = []
    for model in root.findall('.//model'):
        model_pose = _parse_pose(model.findtext('pose'))
        model_x, model_y, _, _, _, model_yaw = model_pose
        for collision in model.findall('.//collision'):
            geom = collision.find('geometry')
            if geom is None:
                continue
            col_pose = _parse_pose(collision.findtext('pose'))
            x = model_x + col_pose[0]
            y = model_y + col_pose[1]
            yaw = model_yaw + col_pose[5]
            box = geom.find('box')
            cylinder = geom.find('cylinder')
            if box is not None:
                size = _parse_floats(box.findtext('size'), 3)
                if size[2] < 0.1:
                    continue
                obstacles.append({
                    'kind': 'box',
                    'x': x,
                    'y': y,
                    'yaw': yaw,
                    'sx': size[0],
                    'sy': size[1],
                })
            elif cylinder is not None:
                radius = float(cylinder.findtext('radius', '0'))
                length = float(cylinder.findtext('length', '0'))
                if length < 0.1:
                    continue
                obstacles.append({
                    'kind': 'cylinder',
                    'x': x,
                    'y': y,
                    'radius': radius,
                })
    return obstacles


def _world_spawn_areas(world_path: str) -> list[dict]:
    try:
        root = ET.parse(os.path.expanduser(world_path)).getroot()
    except (ET.ParseError, OSError):
        return []

    areas = []
    for model in root.findall('.//model'):
        name = model.get('name', '')
        model_pose = _parse_pose(model.findtext('pose'))
        model_x, model_y, _, _, _, model_yaw = model_pose
        for collision in model.findall('.//collision'):
            geom = collision.find('geometry')
            box = geom.find('box') if geom is not None else None
            if box is None:
                continue
            size = _parse_floats(box.findtext('size'), 3)
            if size[2] >= 0.1 or max(size[0], size[1]) >= 99.0:
                continue
            if not name.startswith('zone_'):
                continue
            col_pose = _parse_pose(collision.findtext('pose'))
            areas.append({
                'kind': 'box',
                'x': model_x + col_pose[0],
                'y': model_y + col_pose[1],
                'yaw': model_yaw + col_pose[5],
                'sx': size[0],
                'sy': size[1],
            })
    return areas


def _parse_pose(text: str | None) -> list[float]:
    values = _parse_floats(text, 6)
    return values


def _parse_floats(text: str | None, count: int) -> list[float]:
    values = [float(v) for v in (text or '').split()]
    values += [0.0] * (count - len(values))
    return values[:count]


def _safe_spawns(
    robots: list[dict],
    world_path: str,
    validate_spawns: bool,
    robot_clearance: float,
    search_radius: float,
    search_step: float,
) -> tuple[list[dict], list[str]]:
    if not validate_spawns:
        return robots, []

    obstacles = _world_obstacles(world_path)
    spawn_areas = _world_spawn_areas(world_path)
    if not obstacles:
        return robots, ['spawn validation skipped: no parseable SDF obstacles found']

    placed: list[tuple[float, float]] = []
    adjusted = []
    out = []
    for robot in robots:
        x = float(robot['x'])
        y = float(robot['y'])
        nx, ny = _nearest_free_spawn(
            x, y, obstacles, spawn_areas, placed, robot_clearance,
            search_radius, search_step)
        if (round(nx, 4), round(ny, 4)) != (round(x, 4), round(y, 4)):
            adjusted.append(
                f"{robot['name']}: ({x:.2f}, {y:.2f}) -> ({nx:.2f}, {ny:.2f})")
        placed.append((nx, ny))
        moved = dict(robot)
        moved['x'] = f'{nx:.3f}'
        moved['y'] = f'{ny:.3f}'
        out.append(moved)
    return out, adjusted


def _nearest_free_spawn(
    x: float,
    y: float,
    obstacles: list[dict],
    spawn_areas: list[dict],
    placed: list[tuple[float, float]],
    clearance: float,
    search_radius: float,
    search_step: float,
) -> tuple[float, float]:
    if _is_spawn_free(x, y, obstacles, spawn_areas, placed, clearance):
        return x, y

    step = max(0.05, search_step)
    rings = max(1, math.ceil(search_radius / step))
    for ring in range(1, rings + 1):
        radius = ring * step
        samples = max(16, ring * 12)
        for i in range(samples):
            angle = 2.0 * math.pi * i / samples
            cx = x + radius * math.cos(angle)
            cy = y + radius * math.sin(angle)
            if _is_spawn_free(cx, cy, obstacles, spawn_areas, placed, clearance):
                return cx, cy
    raise RuntimeError(
        f'No free spawn found near ({x:.2f}, {y:.2f}) within {search_radius:.2f} m')


def _is_spawn_free(
    x: float,
    y: float,
    obstacles: list[dict],
    spawn_areas: list[dict],
    placed: list[tuple[float, float]],
    clearance: float,
) -> bool:
    if spawn_areas and not any(_point_in_box(x, y, area, -clearance) for area in spawn_areas):
        return False
    for px, py in placed:
        if math.hypot(x - px, y - py) < clearance * 2.0:
            return False
    for obs in obstacles:
        if obs['kind'] == 'cylinder':
            if math.hypot(x - obs['x'], y - obs['y']) <= obs['radius'] + clearance:
                return False
        else:
            if _point_in_box(x, y, obs, clearance):
                return False
    return True


def _point_in_box(x: float, y: float, box: dict, margin: float) -> bool:
    dx = x - box['x']
    dy = y - box['y']
    c = math.cos(-box['yaw'])
    s = math.sin(-box['yaw'])
    lx = c * dx - s * dy
    ly = s * dx + c * dy
    return (abs(lx) <= box['sx'] / 2.0 + margin and
            abs(ly) <= box['sy'] / 2.0 + margin)


def _multirobot_template_yaml(pkg_share: str, controller: str, drive_type: str) -> str:
    """Base nav2 params file for the fleet, per drive_type.

    diff (the default) keeps using the existing hand-tuned fleet templates —
    no behaviour change for existing fleets. mecanum/ackermann have no such
    hand-tuned template, so the matching single-robot nav2_params_*.yaml (also
    used by slam_nav.launch.py) is namespaced programmatically at launch time
    instead — see _make_robot_params / _common.namespace_nav2_params.
    """
    if drive_type == 'diff':
        fname = 'nav2_multirobot_params_jazzy.yaml' if ROS_DISTRO == 'jazzy' else 'nav2_multirobot_params.yaml'
    else:
        fname = _common.nav2_params_filename(controller, drive_type, ROS_DISTRO)
    return os.path.join(pkg_share, 'config', fname)


def _inject_sim_time(node, value=True):
    """Set use_sim_time in every ros__parameters block of a nav2 params dict.

    The hand-tuned fleet templates carry no use_sim_time, and nav2's RewrittenYaml only
    rewrites keys that already exist, so every Nav2 node ran on the wall clock while TF
    and the sensors ran on sim time (-> 'Transform data too old', wall-stamped /plan).
    """
    if isinstance(node, dict):
        for key, val in node.items():
            if key == 'ros__parameters' and isinstance(val, dict):
                val['use_sim_time'] = value
            else:
                _inject_sim_time(val, value)


def _make_robot_params(
    template_path: str,
    robot_ns: str,
    pkg_share: str,
    initial_pose: dict | None = None,
    nav_map_topic: str = '/map',
    local_scan_cloud: bool = False,
    global_scan: bool = False,
    static_global: bool = False,
    door_speed_topic: str | None = None,
) -> str:
    """Return a namespaced-for-this-robot copy of a nav2 params file as a temp-file path.

    Two kinds of source files are supported:
      - Hand-tuned fleet templates (nav2_multirobot_params*.yaml) already contain
        a literal "ROBOT_NS" placeholder in their text; substituted directly.
      - Plain single-robot nav2_params_*.yaml files (used for drive types that
        don't have a hand-tuned fleet template, e.g. mecanum/ackermann) are
        namespaced programmatically via _common.namespace_nav2_params — one
        source of truth per drive type, shared with slam_nav.launch.py.
    """
    with open(template_path) as f:
        content = f.read()
    if 'ROBOT_NS' in content:
        content = content.replace('ROBOT_NS', robot_ns)
        params = yaml.safe_load(content)
    else:
        params = _common.namespace_nav2_params(yaml.safe_load(content), robot_ns)

    bt_params = params.get('bt_navigator', {}).get('ros__parameters', {})
    if 'default_nav_to_pose_bt_xml' in bt_params:
        bt_params['default_nav_to_pose_bt_xml'] = bt_params['default_nav_to_pose_bt_xml'].replace(
            'replace_with_pkg_share', pkg_share.replace('\\', '/'))
    if initial_pose is not None:
        amcl_params = params.setdefault('amcl', {}).setdefault('ros__parameters', {})
        amcl_params['set_initial_pose'] = True
        amcl_params['initial_pose'] = initial_pose
    # Fleet has no filter mask publishers: inert filter plugins freeze the controller's
    # map->odom TF view (see _common.strip_inert_filters), so drop them from both costmaps.
    for cm in ('local_costmap', 'global_costmap'):
        cm_params = params.get(cm, {}).get(cm, {}).get('ros__parameters', {})
        if 'plugins' in cm_params:
            cm_params['plugins'] = [p for p in cm_params['plugins'] if p not in _common._FILTER_PLUGINS]
    static_layer = (
        params.setdefault('global_costmap', {})
        .setdefault('global_costmap', {})
        .setdefault('ros__parameters', {})
        .setdefault('static_layer', {})
    )
    static_layer['map_topic'] = nav_map_topic
    if local_scan_cloud:
        # relative topic: resolves to /<ns>/scan_odom_cloud (this robot's scan_to_odom_cloud node)
        _common.odom_scan_cloud_patch(params, 'scan_odom_cloud', f'{robot_ns}/base_link')
    if not global_scan:
        # after namespacing: the source key stays 'scan' (only its topic/frames are prefixed)
        dropped = _common.global_drop_scan_patch(params)
        print(f'[nav2_params] {robot_ns}: global costmap LaserScan source '
              f'{"dropped" if dropped else "absent (nothing to drop)"}')
    if static_global:
        # controller:=decentral: other robots are handled by decentral_nav_node, so the GLOBAL costmap stays
        # static-map-only. Otherwise a neighbour seen at <1 m is inflated to lethal over the robot's own cell,
        # NavFn fails ("failed to generate a valid path") and the node has no /plan to follow.
        try:
            params['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']['observation_sources'] = ''
            print(f'[nav2_params] {robot_ns}: decentral -> global costmap obstacle sources cleared')
        except (KeyError, TypeError):
            pass
    if door_speed_topic:
        # Absolute  /gs/speed_limit is the mask topic. A door hold is per robot, so the controller
        # listens on the relative name, which resolves to /<ns>/door_speed_limit.
        params.setdefault('controller_server', {}).setdefault('ros__parameters', {})[
            'speed_limit_topic'] = door_speed_topic
    _inject_sim_time(params)
    content = yaml.safe_dump(params, sort_keys=False)
    tmp = tempfile.NamedTemporaryFile(
        mode='w', suffix=f'_{robot_ns}.yaml', delete=False, prefix='nav2_mr_')
    tmp.write(content)
    tmp.close()
    return tmp.name


def _make_slam_params(template_path: str, robot_ns: str) -> dict:
    """Per-robot slam_toolbox params with a unique local map frame.

    Using map_frame=<ns>/map avoids N slam nodes fighting over map→odom on /tf.
    A static map→<ns>/map TF (spawn offset vs robot1) ties locals into one tree.
    """
    with open(template_path) as f:
        content = f.read().replace('ROBOT_NS', robot_ns)
        params = yaml.safe_load(content) or {}
    slam_params = dict((params.get('slam_toolbox') or {}).get('ros__parameters', {}))
    slam_params.update({
        'odom_frame': f'{robot_ns}/odom',
        'base_frame': f'{robot_ns}/base_link',
        'map_frame': f'{robot_ns}/map',
        'scan_topic': f'/{robot_ns}/scan',
        'map_start_at_dock': True,
        'map_start_pose': [0.0, 0.0, 0.0],
        'use_map_saver': False,
        'enable_interactive_mode': False,
    })
    return slam_params


def _rtabmap_node_for_robot(robot_ns: str, octomap: bool = False) -> Node:
    """Per-robot RTAB-Map lidar SLAM (slam_mode:=multi, lidar_type:=3d, slam_algo:=3d).

    Same params as slam_nav.launch.py's single-robot slam_algo:=3d path (see
    that file for the Grid/* rationale) — Grid/3D:=false projects RTAB-Map's
    3D map to a plain nav_msgs/OccupancyGrid, so this is a drop-in swap for
    the per-robot slam_toolbox node below: same /{ns}/map output topic and
    {ns}/map -> {ns}/odom TF ownership, consumed identically by Nav2,
    map_merge_known, and collab_loop_closure (all backend-agnostic — they
    only look at OccupancyGrid topics, never at how they were produced).

    wait_for_transform is 3.0s (not rtabmap's usual sub-second default): the
    {ns}/base_link -> {ns}/<lidar frame> TF isn't always up yet the instant
    the first PointCloud2 arrives (robot spawn + RSP/TF settling races the
    sensor's own warm-up), and rtabmap treats one failed transform lookup on
    that first frame as fatal — it logs "Could not convert 3d laser scan
    msg!" once and then never processes another message for the rest of the
    run, even though the sensor and TF are both fine moments later. This was
    misdiagnosed twice before landing on the real cause: neither a bigger
    fixed SLAM-start delay (shifts which robot loses the race, doesn't
    remove it) nor a point-cloud structural-validity gate (the frames were
    always structurally valid — verified via a raw-topic diagnostic capturing
    field layout, NaN ratio, and sample XYZ on the first several messages)
    made a difference. Confirmed clean across 3/3 repeated runs at 3.0s vs.
    failing within 2 runs on each of the earlier attempts.
    """
    return Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        namespace=robot_ns,
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'frame_id': f'{robot_ns}/base_link',
            'odom_frame_id': f'{robot_ns}/odom',
            'map_frame_id': f'{robot_ns}/map',
            'subscribe_depth': False,
            'subscribe_rgb': False,
            'subscribe_scan_cloud': True,
            'approx_sync': True,
            'wait_for_transform': 3.0,
            'Reg/Strategy': '1',
            'Icp/PointToPlane': 'true',
            'Grid/Sensor': '0',
            # See slam_nav.launch.py's single-robot rtabmap node for the Grid/3D
            # rationale — /{ns}/map projection to Nav2 is unaffected either way.
            'Grid/3D': 'true' if octomap else 'false',
            'Grid/CellSize': '0.05',
            'Grid/RangeMax': '20.0',
            'Grid/NoiseFilteringRadius': '0.1',
            'Grid/NoiseFilteringMinNeighbors': '5',
            # RayTracing carves FREE cells along the line from sensor to each
            # ground hit — without it, cells only get marked from direct
            # point hits, so the area immediately around/under the robot
            # (which the sparse 16-channel vertical resolution rarely hits
            # directly at close range) stays UNKNOWN/OCCUPIED instead of
            # FREE, walling the robot into a tiny unreachable pocket that
            # frontier exploration and Nav2's planner can never escape.
            'Grid/RayTracing': 'true',
            # Sparse-vertical-resolution ground noise sprinkles small,
            # isolated "obstacle" clusters onto otherwise-flat floor;
            # raising the minimum cluster size filters those out as noise
            # instead of letting them poison the reachable free area.
            'Grid/ClusterRadius': '0.2',
            'Grid/MinClusterSize': '20',
            'Mem/IncrementalMemory': 'true',
        }],
        remappings=[
            ('tf', '/tf'),
            ('tf_static', '/tf_static'),
            ('odom', f'/{robot_ns}/odom'),
            ('scan_cloud', f'/{robot_ns}/points'),
            ('map', f'/{robot_ns}/map'),
            ('/map', f'/{robot_ns}/map'),
        ],
        arguments=['-d'],
    )


def _init_poses_for_merge(robots: list[dict]) -> list[dict]:
    """Local-map origins in the global map frame (origin = robot1 spawn)."""
    ox = float(robots[0]['x'])
    oy = float(robots[0]['y'])
    # Gazebo odom/map axes stay world-aligned; spawn yaw lives in base_link.
    return [
        {'x': float(r['x']) - ox, 'y': float(r['y']) - oy, 'yaw': 0.0}
        for r in robots
    ]


def _resolve_map_file(map_arg: str, world_path: str, pkg_share: str) -> str:
    if map_arg:
        return map_arg
    world_name = os.path.splitext(os.path.basename(world_path))[0]
    home = os.path.expanduser('~')
    candidates = [
        os.path.join(pkg_share, 'maps', f'map_{world_name}.yaml'),
        os.path.join(pkg_share, 'maps', f'{world_name}_map.yaml'),
        os.path.join(home, 'rosnav', 'maps', f'map_{world_name}.yaml'),
        os.path.join(pkg_share, 'maps', 'my_map.yaml'),
    ]
    for c in candidates:
        if os.path.exists(c):
            return c
    return candidates[0]


_resolve_gazebo_world_name = _common.resolve_gazebo_world_name


def _load_node_params(params_path: str, node_name: str) -> dict:
    """Return ros__parameters for a single node from a generated YAML file."""
    with open(params_path) as f:
        content = yaml.safe_load(f) or {}
    return (content.get(node_name) or {}).get('ros__parameters', {})


def _static_map_odom(ns: str, x, y, yaw) -> Node:
    """Fixed map -> <ns>/odom at the robot's spawn pose (sim: odom origin == spawn pose).
    A /tf_static transform can never be 'too old' for a controller, unlike AMCL's or SLAM's."""
    return Node(
        package='tf2_ros', executable='static_transform_publisher',
        name=f'{ns}_map_to_odom', output='screen',
        arguments=['--x', str(x), '--y', str(y), '--z', '0', '--yaw', str(yaw),
                   '--pitch', '0', '--roll', '0', '--frame-id', 'map', '--child-frame-id', f'{ns}/odom'],
        parameters=[{'use_sim_time': True}])


def _initial_pose_pub(robot_ns: str, x: str, y: str, yaw: str) -> ExecuteProcess:
    yaw_f = float(yaw)
    qz = math.sin(yaw_f / 2.0)
    qw = math.cos(yaw_f / 2.0)
    msg = json.dumps({
        'header': {'stamp': 'now', 'frame_id': 'map'},
        'pose': {
            'pose': {
                'position': {'x': float(x), 'y': float(y), 'z': 0.0},
                'orientation': {'z': qz, 'w': qw},
            },
            'covariance': [
                0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.06853891945200942,
            ],
        },
    })
    return ExecuteProcess(
        cmd=[
            'ros2', 'topic', 'pub',
            '--use-sim-time',
            '--qos-reliability', 'best_effort',
            '--wait-matching-subscriptions', '1',
            '--rate', '1',
            '--times', '20',
            '--keep-alive', '1.0',
            f'/{robot_ns}/initialpose',
            'geometry_msgs/msg/PoseWithCovarianceStamped',
            msg,
        ],
        output='screen',
    )


# ──────────────────────────────────────────────────────────────────────────────
# Main launch builder
# ──────────────────────────────────────────────────────────────────────────────
MAPF_CHOICES = ('priority', 'cbs')  # no mutex backend exists (door_zones:= is a per-zone lock, separate)


def _load_cbs_planner():
    """Import scripts/cbs_planner.py (pure loader lives there); installed or source tree."""
    import importlib.util
    here = os.path.dirname(os.path.abspath(__file__))
    cands = [os.path.join(here, '..', 'scripts', 'cbs_planner.py')]
    try:
        cands.append(os.path.join(get_package_share_directory('rosnav_bot'), '..', '..', 'lib',
                                  'rosnav_bot', 'cbs_planner.py'))
    except Exception:
        pass
    for c in cands:
        if os.path.isfile(c):
            spec = importlib.util.spec_from_file_location('cbs_planner_loader', c)
            m = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(m)
            return m
    raise FileNotFoundError('cbs_planner.py not found (needed for mapf_goals_file)')


def _parse_mapf(value: str) -> str:
    v = (value or 'priority').strip().lower()
    if v not in MAPF_CHOICES:
        raise ValueError(f'mapf must be one of: {", ".join(MAPF_CHOICES)} (got {value!r})')
    return v


def _cbs_planner_node(goals_json: str, robot_ns_list: list) -> Node:
    """cbs_planner.py with robots_json = goals (list of {ns, goal_x, goal_y}); goals for
    namespaces not in the fleet are dropped by the caller."""
    return Node(
        package='rosnav_bot', executable='cbs_planner.py', name='cbs_planner', output='screen',
        parameters=[{'use_sim_time': True, 'robots_json': goals_json,
                     'map_topic': '/map'}])


def _build_all(context, pkg_share: str):
    map_arg      = LaunchConfiguration('map').perform(context).strip()
    world_arg    = LaunchConfiguration('world').perform(context).strip()
    # world_name:= is the slam_nav.launch.py spelling; accept it here so it is not silently ignored.
    world_name_alias = LaunchConfiguration('world_name').perform(context).strip()
    if world_name_alias:
        world_arg = world_name_alias
    explore      = _truthy(LaunchConfiguration('explore').perform(context))
    headless     = _truthy(LaunchConfiguration('headless').perform(context))
    local_scan_cloud = _truthy(LaunchConfiguration('local_scan_cloud').perform(context))
    global_scan = _truthy(LaunchConfiguration('global_scan').perform(context))
    prebuilt_loc = LaunchConfiguration('prebuilt_localization').perform(context).strip().lower()
    if prebuilt_loc not in ('static', 'amcl'):
        raise ValueError('prebuilt_localization must be one of: static, amcl')
    explore_loc = LaunchConfiguration('explore_localization').perform(context).strip().lower()
    if explore_loc not in ('static', 'amcl'):
        raise ValueError('explore_localization must be one of: static, amcl')
    fleet_mgmt   = _truthy(LaunchConfiguration('fleet_mgmt').perform(context))
    mapf         = _parse_mapf(LaunchConfiguration('mapf').perform(context))
    mapf_goals_json = LaunchConfiguration('mapf_goals_json').perform(context).strip() or '[]'
    mapf_goals_file = LaunchConfiguration('mapf_goals_file').perform(context).strip()
    mapf_file_warn = None
    if mapf == 'cbs' and mapf_goals_file:
        _cbs_mod = _load_cbs_planner()
        mapf_file_goals = _cbs_mod.load_goals(os.path.expanduser(mapf_goals_file))  # raises with a clear message
        if mapf_goals_json != '[]':
            mapf_file_warn = ('[multi_robot] both mapf_goals_file and mapf_goals_json given - '
                              'mapf_goals_file wins')
        mapf_goals_json = json.dumps(mapf_file_goals)
    merge_scans  = _truthy(LaunchConfiguration('merge_scans').perform(context))
    follow       = _truthy(LaunchConfiguration('follow').perform(context))
    follow_spacing = float(LaunchConfiguration('follow_spacing').perform(context))
    door_zones = _truthy(LaunchConfiguration('door_zones').perform(context))
    door_zones_json = LaunchConfiguration('door_zones_json').perform(context)
    cbf = _truthy(LaunchConfiguration('cbf').perform(context))
    slam_mode = LaunchConfiguration('slam_mode').perform(context).strip().lower()
    collab_loop_closure = _truthy(LaunchConfiguration('collab_loop_closure').perform(context))
    frontier_detector = LaunchConfiguration('frontier_detector').perform(context).strip()
    frontier_scorer = LaunchConfiguration('frontier_scorer').perform(context).strip()
    allocation = LaunchConfiguration('allocation').perform(context).strip()
    explorer_backend = _common.resolve_explorer(LaunchConfiguration('explorer').perform(context))
    explore_bt = LaunchConfiguration('explore_bt').perform(context).strip()
    distance_weight = float(LaunchConfiguration('distance_weight').perform(context).strip())
    info_gain_weight = float(LaunchConfiguration('info_gain_weight').perform(context).strip())
    potential_scale = float(LaunchConfiguration('potential_scale').perform(context).strip())
    gain_scale = float(LaunchConfiguration('gain_scale').perform(context).strip())
    validate_on_costmap = _truthy(LaunchConfiguration('validate_on_costmap').perform(context))
    costmap_max_cost = int(float(LaunchConfiguration('costmap_max_cost').perform(context).strip()))
    goal_pullback = float(LaunchConfiguration('goal_pullback').perform(context).strip())
    hysteresis_radius = float(LaunchConfiguration('hysteresis_radius').perform(context).strip())
    hysteresis_gain = float(LaunchConfiguration('hysteresis_gain').perform(context).strip())
    separation_weight = float(LaunchConfiguration('separation_weight').perform(context).strip())
    slam_watchdog_on = LaunchConfiguration('slam_watchdog').perform(context).strip().lower() in ('true', '1')
    separation_radius = float(LaunchConfiguration('separation_radius').perform(context).strip())
    frontier_clearance_radius = float(LaunchConfiguration('frontier_clearance_radius').perform(context).strip())
    failed_goal_radius = float(LaunchConfiguration('failed_goal_radius').perform(context).strip())
    failed_goal_cooldown = float(LaunchConfiguration('failed_goal_cooldown').perform(context).strip())
    publish_markers = _truthy(LaunchConfiguration('publish_markers').perform(context))
    nav_wait_warn_sec = float(LaunchConfiguration('nav_wait_warn_sec').perform(context).strip())
    tf_wait_warn_sec = float(LaunchConfiguration('tf_wait_warn_sec').perform(context).strip())
    robot_count = int(LaunchConfiguration('robot_count').perform(context).strip())
    robot_layout = LaunchConfiguration('robot_layout').perform(context).strip()
    spawn_x = float(LaunchConfiguration('spawn_x').perform(context).strip())
    spawn_y = float(LaunchConfiguration('spawn_y').perform(context).strip())
    spawn_z = float(LaunchConfiguration('spawn_z').perform(context).strip())
    spawn_yaw = float(LaunchConfiguration('spawn_yaw').perform(context).strip())
    spawn_spacing = float(LaunchConfiguration('spawn_spacing').perform(context).strip())
    validate_spawns = _truthy(LaunchConfiguration('validate_spawns').perform(context))
    robot_clearance = float(LaunchConfiguration('robot_clearance').perform(context).strip())
    spawn_search_radius = float(LaunchConfiguration('spawn_search_radius').perform(context).strip())
    spawn_search_step = float(LaunchConfiguration('spawn_search_step').perform(context).strip())
    nav2_start_delay = float(LaunchConfiguration('nav2_start_delay').perform(context).strip())
    robot_start_stagger = float(LaunchConfiguration('robot_start_stagger').perform(context).strip())
    amcl_start_delay = float(LaunchConfiguration('amcl_start_delay').perform(context).strip())
    robots_json = LaunchConfiguration('robots_json').perform(context).strip()
    drive_type = LaunchConfiguration('drive_type').perform(context).strip().lower()
    robot_model = LaunchConfiguration('robot_model').perform(context).strip().lower()
    controller = LaunchConfiguration('controller').perform(context).strip().lower()
    decentral_ctrl = LaunchConfiguration('decentral_ctrl').perform(context).strip().lower()
    decentral_swarm = LaunchConfiguration('decentral_swarm').perform(context).strip().lower()
    decentral_swarm_leader = LaunchConfiguration('decentral_swarm_leader').perform(context).strip().lower() in ('1', 'true', 'yes')
    decentral_record_dir = LaunchConfiguration('decentral_record_dir').perform(context).strip()
    lidar_type = LaunchConfiguration('lidar_type').perform(context).strip().lower()
    if lidar_type == '3d' and drive_type != 'diff':
        print(f'[multi_robot] lidar_type=3d only supported for drive_type:=diff '
              f'(got drive_type:={drive_type}) — falling back to 2d')
        lidar_type = '2d'
    lidar3d_height = LaunchConfiguration('lidar3d_height').perform(context).strip()
    lidar3d_vfov_deg = LaunchConfiguration('lidar3d_vfov_deg').perform(context).strip()
    octomap = _common.truthy(LaunchConfiguration('octomap').perform(context))
    if slam_mode not in ('single', 'multi'):
        raise ValueError('slam_mode must be one of: single, multi')

    slam_algo = LaunchConfiguration('slam_algo').perform(context).strip().lower()
    rtabmap_db = os.path.expanduser(
        LaunchConfiguration('rtabmap_db').perform(context).strip())
    run_cslam = False
    if slam_algo == 'cslam':
        if slam_mode != 'multi':
            print('[multi_robot] slam_algo=cslam only applies to slam_mode:=multi — ignoring')
            slam_algo = '2d'
        elif lidar_type != '3d':
            print('[multi_robot] slam_algo=cslam requires lidar_type:=3d — falling back to slam_algo=2d')
            slam_algo = '2d'
        elif not _common.package_available('cslam'):
            print('[multi_robot] slam_algo=cslam requested but `cslam` is not built — falling back')
            slam_algo = '3d'
        else:
            run_cslam = True
            slam_algo = '3d'
    if slam_algo == 'vslam':
        if slam_mode != 'multi':
            print('[multi_robot] slam_algo=vslam only applies to slam_mode:=multi — falling back to 2d')
            slam_algo = '2d'
        elif not _common.package_available('rtabmap_slam'):
            print('[multi_robot] slam_algo=vslam needs ros-humble-rtabmap-ros — falling back to 2d')
            slam_algo = '2d'
        elif rtabmap_db:
            db_dir = os.path.dirname(os.path.abspath(
                rtabmap_db if rtabmap_db.endswith('.db') else rtabmap_db + '_x.db'))
            os.makedirs(db_dir or '.', exist_ok=True)
    if slam_algo == '3d' and lidar_type != '3d':
        print('[multi_robot] slam_algo=3d requires lidar_type:=3d — falling back to slam_algo=2d')
        slam_algo = '2d'
    if slam_algo == '3d' and slam_mode != 'multi':
        print('[multi_robot] slam_algo=3d only applies to slam_mode:=multi — falling back to slam_algo=2d')
        slam_algo = '2d'
    if slam_algo == '3d':
        try:
            get_package_share_directory('rtabmap_slam')
        except Exception:
            print('[multi_robot] slam_algo=3d requested but ros-humble-rtabmap-ros is not '
                  'installed (sudo apt install ros-humble-rtabmap-ros) — falling back to slam_algo=2d')
            slam_algo = '2d'
            run_cslam = False

    enable_rgbd_arg = LaunchConfiguration('enable_rgbd').perform(context).strip().lower()
    enable_rgbd = 'true' if (
        slam_algo == 'vslam' or _common.truthy(enable_rgbd_arg)) else 'false'

    slam_pkg     = get_package_share_directory('slam_toolbox')
    urdf_filename = _common.urdf_filename_for(drive_type, robot_model)

    # Resolve world file
    if os.path.isabs(world_arg) and os.path.isfile(world_arg):
        world_path = world_arg
    else:
        world_name = world_arg or 'cafe'
        # Allow bare name ("maze") or filename ("maze.world")
        world_name = os.path.splitext(os.path.basename(world_name))[0]
        world_path = os.path.join(pkg_share, 'worlds', f'{world_name}.world')

    world_stem   = os.path.splitext(os.path.basename(world_path))[0]
    gazebo_world_name = _resolve_gazebo_world_name(world_path)
    map_prefix   = _common.default_map_save_prefix(world_stem)
    template_yaml = _multirobot_template_yaml(pkg_share, controller, drive_type)
    slam_template_yaml = os.path.join(
        pkg_share, 'config',
        'mapper_params_per_robot.yaml' if slam_mode == 'multi'
        else 'mapper_params_multirobot.yaml')
    robots = _resolve_robots(
        robot_count, robot_layout, spawn_x, spawn_y, spawn_z, spawn_yaw,
        spawn_spacing, robots_json)
    robots, spawn_adjustments = _safe_spawns(
        robots, world_path, validate_spawns, robot_clearance,
        spawn_search_radius, spawn_search_step)

    actions = _common.pulse_env_actions(_truthy(LaunchConfiguration('pulse').perform(context))) + [
        LogInfo(msg=f'[multi_robot] world = {world_path}'),
        LogInfo(msg=f'[multi_robot] fleet = {[r["name"] for r in robots]}'),
        LogInfo(msg=f'[multi_robot] spawn poses = {[(r["name"], r["x"], r["y"]) for r in robots]}'),
        LogInfo(msg=f'[multi_robot] explore = {explore}'),
        LogInfo(msg=f'[multi_robot] slam_mode = {slam_mode}'
                    + (f' (slam_algo={slam_algo})' if slam_mode == 'multi' else '')),
    ] + ([LogInfo(msg=f'[multi_robot] octomap = {octomap} (Grid/3D={"true" if octomap else "false"})')]
         if slam_algo == '3d' else []) + [
        LogInfo(msg=f'[multi_robot] drive_type = {drive_type}, controller = {controller}, urdf = {urdf_filename}'),
        LogInfo(msg=f'[multi_robot] nav2 template = {os.path.basename(template_yaml)} '
                    f'({"hand-tuned fleet template" if "ROBOT_NS" in open(template_yaml).read() else "single-robot params, namespaced at launch"})'),
    ]
    for msg in spawn_adjustments:
        actions.append(LogInfo(msg=f'[multi_robot] adjusted spawn: {msg}'))

    # ── Gazebo server + GUI ───────────────────────────────────────────────────
    actions.append(_common.gazebo_server_action(world_path, pkg_share))
    if not headless:
        actions.append(_common.gazebo_client_action(pkg_share))
        actions.append(_common.gz_camera_follow(robots[0]['name']))

    # Bridge the Gazebo clock exactly once.
    # Multiple /clock bridges can race and produce backward time jumps.
    actions.append(Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'))

    # Bridge Gazebo's global TF exactly once. The Gazebo /tf stream already
    # contains all spawned robots, so duplicating this bridge per-robot causes
    # repeated transforms and cross-namespace contamination.
    actions.append(Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='tf_bridge_global',
        arguments=['/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
        output='screen'))

    # ── Shared map source ─────────────────────────────────────────────────────
    if explore and slam_mode == 'single':
        # SLAM Toolbox (robot1's 2D lidar → shared /map)
        actions += [
            LogInfo(msg=f'[multi_robot] SLAM mode — map will be auto-saved to {map_prefix}'),
            # Started directly (the stock online_async_launch.py is just this one Node) so it can respawn:
            # slam_stall_watchdog.py kills a hung slam_toolbox and respawn brings up a fresh one.
            TimerAction(
                period=6.0,
                actions=[Node(
                    package='slam_toolbox',
                    executable='async_slam_toolbox_node',
                    name='slam_toolbox',
                    output='screen',
                    parameters=[os.path.join(pkg_share, 'config', 'mapper_params_multirobot.yaml'),
                                {'use_sim_time': True}],
                    respawn=True,
                    respawn_delay=2.0)]),
        ]
        if slam_watchdog_on:
            _slam_ns = robots[0]['name']
            actions.append(TimerAction(period=30.0, actions=[
                LogInfo(msg=f'[multi_robot] slam_stall_watchdog ENABLED for {_slam_ns} (restarts slam_toolbox if map->odom goes stale)'),
                Node(package='rosnav_bot', executable='slam_stall_watchdog.py',
                     name='slam_stall_watchdog', output='screen',
                     parameters=[{'use_sim_time': True,
                                  'map_frame': 'map', 'odom_frame': f'{_slam_ns}/odom',
                                  'base_frame': f'{_slam_ns}/base_link',
                                  'scan_topic': f'/{_slam_ns}/scan'}])]))
    elif explore:
        init_poses = _init_poses_for_merge(robots)
        # Static map → robotN/map so Nav2 can resolve map→base_link while each
        # slam_toolbox owns a private robotN/map→robotN/odom transform.
        for robot, pose in zip(robots, init_poses):
            ns = robot['name']
            actions.append(Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name=f'{ns}_global_to_local_map',
                arguments=[
                    str(pose['x']), str(pose['y']), '0',
                    str(pose['yaw']), '0', '0',
                    'map', f'{ns}/map',
                ],
                output='screen'))
        pose_topic = '/collab/poses' if collab_loop_closure else ''
        actions += [
            LogInfo(msg='[multi_robot] multi-SLAM mode — per-robot /robotN/map + known-pose merge → /map_merged'),
            TimerAction(
                period=12.0,
                actions=[Node(
                    package='rosnav_bot',
                    executable='map_merge_known.py',
                    name='map_merge_known',
                    output='screen',
                    parameters=[{
                        'robot_namespaces': ','.join(r['name'] for r in robots),
                        'init_poses_json': json.dumps(init_poses),
                        'pose_topic': pose_topic,
                        'output_topic': '/map_merged',
                        'world_frame': 'map',
                        'publish_rate': 2.0,
                        'use_sim_time': True,
                    }])]),
        ]
        if collab_loop_closure and len(robots) > 1:
            actions += [
                LogInfo(msg='[multi_robot] collab_loop_closure — correcting inter-robot SLAM drift → /collab/poses'),
                TimerAction(
                    period=14.0,
                    actions=[Node(
                        package='rosnav_bot',
                        executable='collab_loop_closure.py',
                        name='collab_loop_closure',
                        output='screen',
                        parameters=[{
                            'robot_namespaces': ','.join(r['name'] for r in robots),
                            'init_poses_json': json.dumps(init_poses),
                            'output_topic': '/collab/poses',
                            'publish_markers': publish_markers,
                            'use_sim_time': True,
                        }])]),
            ]
    else:
        # Static map_server
        resolved_map = _resolve_map_file(map_arg, world_path, pkg_share)
        actions += [
            LogInfo(msg=f'[multi_robot] static map = {resolved_map}'),
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[{'use_sim_time': True, 'yaml_filename': resolved_map}]),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_map',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'autostart': True,
                    'node_names': ['map_server'],
                }]),
        ]

    # ── Per-robot groups ──────────────────────────────────────────────────────
    # SLAM map origin = robot1's odom origin = robot1's Gazebo world start position.
    # All AMCL initial poses must be in map frame, so subtract robot1's world coords.
    # explore:=false uses a pre-built map saved in the world frame, so no offset:
    # subtracting robot1's spawn would mislocalise AMCL whenever robot1 is not
    # spawned at the world origin (e.g. a safe-spawn relocation).
    slam_x_f = float(robots[0]['x']) if explore else 0.0
    slam_y_f = float(robots[0]['y']) if explore else 0.0

    # Ackermann robots can't reach goals inside their turning radius.
    min_goal_overrides = ','.join(
        f"{r['name']}:0.8" for r in robots
        if _robot_profile(r, pkg_share, drive_type, controller, robot_model)['drive_type'] == 'ackermann')

    for idx, robot in enumerate(robots):
        ns  = robot['name']
        x, y, z, yaw = robot['x'], robot['y'], robot['z'], robot['yaw']
        is_slam_robot = explore and (slam_mode == 'multi' or idx == 0)
        profile = _robot_profile(robot, pkg_share, drive_type, controller, robot_model)
        r_drive, r_template, r_urdf = profile['drive_type'], profile['template'], profile['urdf']
        actions.append(LogInfo(msg=f'[multi_robot] {ns}: drive_type={r_drive} '
                                   f'controller={profile["controller"]} urdf={r_urdf}'))

        # Convert Gazebo world coords → map frame coords for AMCL.
        # Map origin = robot1's starting world position, so offset by robot1's spawn.
        map_x = str(float(x) - slam_x_f)
        map_y = str(float(y) - slam_y_f)

        # Template → per-robot YAML (ROBOT_NS substituted)
        initial_pose = None
        if not is_slam_robot:
            initial_pose = {
                'x': float(x) - slam_x_f,
                'y': float(y) - slam_y_f,
                'z': 0.0,
                'yaw': float(yaw),
            }
        nav_map_topic = '/map_merged' if explore and slam_mode == 'multi' else '/map'
        robot_params = _make_robot_params(r_template, ns, pkg_share, initial_pose, nav_map_topic,
                                          local_scan_cloud=local_scan_cloud, global_scan=global_scan,
                                          static_global=(profile['controller'] == 'decentral'),
                                          door_speed_topic=('door_speed_limit' if door_zones else None))
        actions.append(LogInfo(msg=f'[multi_robot] {ns}: global_scan={global_scan}; nav2 params -> {robot_params} (map_topic={nav_map_topic})'))

        # Robot State Publisher — frame_prefix + namespace arg makes TF frames unique per robot
        rsp = _common.rsp_include(
            pkg_share, os.path.join(pkg_share, 'urdf', r_urdf),
            frame_prefix=f'{ns}/', namespace=ns, lidar_type=lidar_type,
            lidar3d_height=lidar3d_height, lidar3d_vfov_deg=lidar3d_vfov_deg,
            enable_camera=enable_rgbd, enable_rgbd=enable_rgbd)

        # Spawn in Gazebo
        spawn = _common.spawn_robot_node(
            gazebo_world_name, f'/{ns}/robot_description', ns, x, y, z, yaw)

        # Gazebo ↔ ROS bridge (lidar, odom, cmd_vel)
        # TF is handled by dedicated bridge nodes below to avoid the /{ns}/tf empty-topic problem.
        # The gz-side lidar topic is fixed to {ns}/scan by lidar.xacro, so the bridge
        # argument below must keep that name — the remapping is what renames the ROS-side
        # output to scan_raw, freeing "scan" for laser_filter's cleaned republish.
        bridge_args = [
            f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/{ns}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            f'/{ns}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        ]
        bridge_remaps = []
        if lidar_type == '3d':
            # gz-sim's gpu_lidar publishes gz.msgs.PointCloudPacked on a nested
            # "<topic>/points" — bridge that, remap to /{ns}/points. No LaserScan
            # on /scan; pointcloud_to_scan projects the cloud → scan_raw.
            bridge_args.append(
                f'/{ns}/points/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked')
            bridge_remaps.append((f'/{ns}/points/points', f'/{ns}/points'))
        else:
            bridge_args.append(
                f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan')
            bridge_remaps.append((f'/{ns}/scan', f'/{ns}/scan_raw'))
        if enable_rgbd == 'true':
            rgbd_args, rgbd_remaps = _common.multi_robot_rgbd_bridge_args(ns)
            bridge_args.extend(rgbd_args)
            bridge_remaps.extend(rgbd_remaps)
        bridge = Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            namespace=ns,
            arguments=bridge_args,
            remappings=bridge_remaps,
            output='screen')

        laser_filter = _common.laser_filter_node(pkg_share, namespace=ns)
        points_to_scan = (
            _common.pointcloud_to_scan_node(namespace=ns) if lidar_type == '3d' else None)

        # AMCL — localises against /map (shared).
        # Skipped for robot1 in SLAM mode (SLAM provides the map→odom TF).
        amcl_node = Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            namespace=ns,
            output='screen',
            parameters=[_load_node_params(robot_params, 'amcl'), {'use_sim_time': True}],
            remappings=[
                ('tf', '/tf'),
                ('tf_static', '/tf_static'),
                ('map', '/map'),
                ('/map', '/map'),
            ])

        amcl_lc = Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            namespace=ns,
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': ['amcl'],
            }])

        # opennav_docking — only the diff-drive template carries a tuned
        # docking_server: section (see nav2_multirobot_params.yaml); mecanum/
        # ackermann get no docking_server section, so skip it entirely rather
        # than starting a node with no dock config. Runs alongside nav2_group
        # via its own small lifecycle manager, independent of the shared
        # nav2_navigation_global_tf.launch.py bringup used by every drive_type.
        docking_actions = []
        if r_drive == 'diff':
            docking_node = Node(
                package='opennav_docking',
                executable='opennav_docking',
                name='docking_server',
                namespace=ns,
                output='screen',
                parameters=[_load_node_params(robot_params, 'docking_server'), {'use_sim_time': True}],
            )
            docking_lc = Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_docking',
                namespace=ns,
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'autostart': True,
                    'node_names': ['docking_server'],
                    # Nav2 Humble quirk: opennav_docking's Navigator::on_configure()
                    # declares 'navigator_bt_xml' unconditionally and cleanup never
                    # undeclares it, so a 2nd configure (after a bond-timeout reset
                    # under CPU starvation) throws 'already been declared' and the
                    # node is dead. Disable the bond (0.0) so a missed heartbeat can
                    # never trigger that reset; docking is non-critical for navigation.
                    'bond_timeout': 0.0,
                }])
            docking_actions = [docking_node, docking_lc]

        # Nav2 navigation stack (planner, controller, bt_navigator, …)
        # Pass namespace so RewrittenYaml wraps params under the robot key, making
        # /robot1/controller_server find its parameters. MPPI critics survive yaml.dump.
        nav2_args = {
            'use_sim_time': 'true',
            'params_file': robot_params,
            'namespace': ns,
        }
        if profile['controller'] == 'decentral':
            # controller:=decentral — scripts/decentral_nav_node.py publishes /<ns>/cmd_vel_nav from
            # this robot's Nav2 /plan + the other robots' poses; controller_server stays up only for
            # FollowPath goal/progress handling and its velocity goes to an unused topic.
            nav2_args['controller_cmd_vel'] = 'cmd_vel_nav_dwb_unused'
            others = [r['name'] for r in robots if r['name'] != ns]
            docking_actions = list(docking_actions) + [
                LogInfo(msg=f'[multi_robot] {ns}: controller:=decentral -> decentral_nav_node '
                            f'(ctrl={decentral_ctrl}, swarm={decentral_swarm or "off"}, neighbors={others})'),
                Node(package='rosnav_bot', executable='decentral_nav_node.py', name='decentral_nav',
                     namespace=ns, output='screen',
                     parameters=[{'use_sim_time': True, 'ctrl': decentral_ctrl, 'neighbors': others,
                                   'swarm': decentral_swarm, 'swarm_leader': decentral_swarm_leader,
                                  'record_path': (f'{decentral_record_dir}/{ns}_ticks.jsonl' if decentral_record_dir else '')}],
                     remappings=[('tf', '/tf'), ('tf_static', '/tf_static')])]
        if cbf and len(robots) > 1:
            nav2_args['smoother_cmd_vel'] = 'cmd_vel_pre_cbf'
        nav2 = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', 'nav2_navigation_global_tf.launch.py')),
            launch_arguments=nav2_args.items())
        if cbf and len(robots) > 1:
            others = [r['name'] for r in robots if r['name'] != ns]
            docking_actions.append(_common.cbf_node(ns, others))

        if slam_algo == 'vslam':
            if rtabmap_db.endswith('.db'):
                stem, ext = os.path.splitext(rtabmap_db)
                robot_db = f'{stem}_{ns}{ext}'
            elif rtabmap_db:
                robot_db = f'{rtabmap_db}_{ns}.db'
            else:
                robot_db = ''
            slam_node = _common.rtabmap_vslam_node(
                namespace=ns,
                localization=False,
                database_path=robot_db,
                wait_for_transform=3.0,
                octomap=octomap,
            )
        elif slam_algo == '3d':
            slam_node = _rtabmap_node_for_robot(ns, octomap)
        else:
            slam_node = Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                namespace=ns,
                output='screen',
                respawn=True,            # slam_stall_watchdog kills a hung node; this brings a fresh one up
                respawn_delay=2.0,
                parameters=[_make_slam_params(slam_template_yaml, ns), {'use_sim_time': True}],
                remappings=[
                    ('tf', '/tf'),
                    ('tf_static', '/tf_static'),
                    ('map', f'/{ns}/map'),
                    ('/map', f'/{ns}/map'),
                ])

        # Assemble per-robot actions
        nav2_group = nav2
        robot_stagger = idx * robot_start_stagger
        robot_nav2_delay = nav2_start_delay + robot_stagger
        robot_amcl_delay = amcl_start_delay + robot_stagger
        initial_pose_delay = robot_amcl_delay + 3.0
        amcl_nav2_delay = robot_amcl_delay + 6.0
        static_amcl_delay = 5.0 + robot_stagger
        static_initial_pose_delay = static_amcl_delay + 3.0
        static_nav2_delay = static_amcl_delay + 6.0

        # Sole {ns}/odom -> {ns}/base_link TF broadcaster (wheel odom + IMU
        # fused): the drive plugin's own TF is routed off /tf (see
        # gazebo_control*.xacro), same as single-robot slam_nav.launch.py.
        ekf_filter = _common.localization_filter_node(pkg_share, namespace=ns, filter_type='ekf')

        per_robot = [rsp, spawn, bridge, ekf_filter]
        if points_to_scan is not None:
            per_robot.append(points_to_scan)
        per_robot.append(laser_filter)
        if local_scan_cloud:
            per_robot.append(Node(
                package='rosnav_bot', executable='scan_to_odom_cloud.py', name='scan_to_odom_cloud',
                namespace=ns, output='screen',
                parameters=[{'scan_topic': 'scan', 'cloud_topic': 'scan_odom_cloud',
                             'target_frame': f'{ns}/odom', 'use_sim_time': True}],
                remappings=[('tf', '/tf'), ('tf_static', '/tf_static')]))

        if is_slam_robot:
            # SLAM handles localisation for this robot.
            slam_actions = []
            if slam_mode == 'multi':
                # Start SLAM only after the robots have spawned and settled: the first scan it integrates
                # defines the map seed. Starting at 6 s it sometimes took an early scan (1.7 m star, 8 occupied
                # cells) and the map then stayed 3.6 m2 while every frontier was marked visited.
                slam_actions.append(TimerAction(period=14.0 + robot_stagger, actions=[slam_node]))
                if slam_watchdog_on:
                    slam_actions.append(TimerAction(period=30.0 + robot_stagger, actions=[
                        LogInfo(msg=f'[multi_robot] {ns}: slam_stall_watchdog ENABLED (restarts its slam_toolbox if map->odom goes stale)'),
                        Node(package='rosnav_bot', executable='slam_stall_watchdog.py',
                             name='slam_stall_watchdog', namespace=ns, output='screen',
                             parameters=[{'use_sim_time': True,
                                          'map_frame': 'map', 'odom_frame': f'{ns}/odom',
                                          'base_frame': f'{ns}/base_link',
                                          'scan_topic': f'/{ns}/scan',
                                          'deserialize_service': f'/{ns}/slam_toolbox/deserialize_map',
                                          'process_also_match': f'__ns:=/{ns}'}],
                             remappings=[('/tf', '/tf'), ('/tf_static', '/tf_static')])]))
                if run_cslam:
                    slam_actions.append(TimerAction(
                        period=8.0 + robot_stagger,
                        actions=_common.cslam_lidar_nodes(
                            pkg_share, robot_id=idx, max_nb_robots=len(robots), namespace=ns)))
            actions.append(LogInfo(
                msg=f'[multi_robot] {ns}: SLAM-localized, nav2 t={robot_nav2_delay:.1f}s'))
            per_robot += [
                *slam_actions,
                TimerAction(period=robot_nav2_delay, actions=[nav2_group, *docking_actions]),
            ]
        elif explore and explore_loc == 'static':
            # AMCL re-initialises on every republished SLAM /map, so a robot standing still
            # never publishes map->odom and its controller fails with 'Transform data too old'
            # (-> instant fake success, robot never moves). In sim each robot's odom origin is its
            # spawn pose, so a fixed map->odom at that pose is exact and cannot go stale.
            actions.append(LogInfo(
                msg=f'[multi_robot] {ns}: static map->{ns}/odom at ({map_x}, {map_y}, yaw {yaw}) '
                    f'(explore_localization:=static), nav2 t={static_nav2_delay:.1f}s'))
            per_robot += [
                TimerAction(period=static_amcl_delay, actions=[_static_map_odom(ns, map_x, map_y, yaw)]),
                TimerAction(period=static_nav2_delay, actions=[nav2_group, *docking_actions]),
            ]
        elif explore:
            # Other robots in explore mode: need AMCL to localise on SLAM map.
            # Stagger each robot so Nav2 lifecycle activation does not stampede.
            actions.append(LogInfo(
                msg=f'[multi_robot] {ns}: AMCL t={robot_amcl_delay:.1f}s, '
                    f'initialpose t={initial_pose_delay:.1f}s, nav2 t={amcl_nav2_delay:.1f}s'))
            per_robot += [
                TimerAction(period=robot_amcl_delay, actions=[
                    amcl_node,
                    amcl_lc,
                ]),
                TimerAction(period=initial_pose_delay, actions=[_initial_pose_pub(ns, map_x, map_y, yaw)]),
                TimerAction(period=amcl_nav2_delay, actions=[nav2_group, *docking_actions]),
            ]
        elif prebuilt_loc == 'static':
            actions.append(LogInfo(
                msg=f'[multi_robot] {ns}: static map->{ns}/odom at ({map_x}, {map_y}, yaw {yaw}) '
                    f'(prebuilt_localization:=static), nav2 t={static_nav2_delay:.1f}s'))
            per_robot += [
                TimerAction(period=static_amcl_delay, actions=[_static_map_odom(ns, map_x, map_y, yaw)]),
                TimerAction(period=static_nav2_delay, actions=[nav2_group, *docking_actions]),
            ]
        else:
            # Pre-built map mode: all robots use AMCL
            actions.append(LogInfo(
                msg=f'[multi_robot] {ns}: AMCL t={static_amcl_delay:.1f}s, '
                    f'initialpose t={static_initial_pose_delay:.1f}s, nav2 t={static_nav2_delay:.1f}s'))
            per_robot += [
                TimerAction(period=static_amcl_delay, actions=[
                    amcl_node,
                    amcl_lc,
                ]),
                TimerAction(period=static_initial_pose_delay, actions=[_initial_pose_pub(ns, map_x, map_y, yaw)]),
                TimerAction(period=static_nav2_delay, actions=[nav2_group, *docking_actions]),
            ]

        actions.append(GroupAction(per_robot))

    # ── Auxiliary-scan map fusion (opt-in, merge_scans:=true) ──────────────────
    # robot1 drives slam_toolbox exclusively (see mapper_params_multirobot.yaml);
    # every other robot only localises via AMCL, so its scans never reach /map.
    # This node layers those robots' scans into cells slam_toolbox still marks
    # unknown, publishing /map_fused for consumers that opt in — it never
    # touches slam_toolbox, AMCL, or /map itself. Default (merge_scans:=false)
    # leaves the existing SLAM/localisation pipeline completely untouched.
    frontier_map_topic = '/map_merged' if explore and slam_mode == 'multi' else '/map'
    if explore and merge_scans and slam_mode == 'single':
        aux_robots = ','.join(r['name'] for r in robots[1:])
        frontier_map_topic = '/map_fused'
        if aux_robots:
            actions.append(TimerAction(
                period=20.0,
                actions=[Node(
                    package='rosnav_bot',
                    executable='map_fusion.py',
                    name='map_fusion',
                    output='screen',
                    parameters=[{
                        'use_sim_time': True,
                        'robot_namespaces': aux_robots,
                        'base_map_topic': '/map',
                        'output_topic': frontier_map_topic,
                    }])]))
            actions.append(LogInfo(
                msg=f'[multi_robot] map_fusion will start at t=20s fusing [{aux_robots}] -> {frontier_map_topic}'))
    elif explore and merge_scans and slam_mode == 'multi':
        actions.append(LogInfo(
            msg='[multi_robot] merge_scans ignored in slam_mode:=multi; using /map_merged from map_merge_known'))

    # ── Convoy / leader-follower (opt-in, follow:=true) ───────────────────────
    if follow and len(robots) > 1:
        actions.append(TimerAction(
            period=25.0,
            actions=[
                LogInfo(msg=f'[multi_robot] follow:=true — {robots[0]["name"]} leads, '
                            f'{[r["name"] for r in robots[1:]]} trail at {follow_spacing} m'),
                Node(package='rosnav_bot', executable='leader_follower.py', name='leader_follower',
                     output='screen',
                     parameters=[{'use_sim_time': True, 'leader': robots[0]['name'],
                                  'followers': ','.join(r['name'] for r in robots[1:]),
                                  'spacing': follow_spacing}])]))
    elif follow:
        actions.append(LogInfo(msg='[multi_robot] follow:=true needs robot_count >= 2 — ignored'))

    if door_zones:
        actions.append(LogInfo(msg=f'[multi_robot] door_zones:=true — one robot at a time, '
                                    f'hold publishes /<ns>/door_hold and /<ns>/door_speed_limit'))
        actions.append(_common.door_zone_node([r['name'] for r in robots], door_zones_json))
    if cbf and len(robots) < 2:
        actions.append(LogInfo(msg='[multi_robot] cbf:=true needs robot_count >= 2 — ignored'))
    elif cbf:
        actions.append(LogInfo(msg='[multi_robot] cbf:=true — velocity smoother -> cbf_safety_filter -> /<ns>/cmd_vel'))

    # ── Exploration (explore mode only) ───────────────────────────────────────
    robot_ns_list = ','.join(r['name'] for r in robots)
    robot_namespaces = [r['name'] for r in robots]
    if explore:
        explore_delay = 22.0 if slam_mode == 'multi' else (21.0 if merge_scans else 20.0)
        if explorer_backend == 'builtin':
            actions.append(TimerAction(
                period=explore_delay,
                actions=[Node(
                    package='rosnav_bot',
                    executable='frontier_coordinator.py',
                    name='frontier_coordinator',
                    output='screen',
                    # a crashed coordinator stalled the whole fleet at 3% coverage (fault bench 2026-11-11)
                    respawn=True,
                    respawn_delay=2.0,
                    parameters=[{
                        # Gazebo sim: goals must be stamped with sim time, otherwise Nav2's
                        # controller sees wall-clock stamps vs sim-time TF ("Transform data too old").
                        'use_sim_time': True,
                        'robot_namespaces': robot_ns_list,
                        'map_save_path': map_prefix,
                        'map_topic': frontier_map_topic,
                        'frontier_detector': frontier_detector,
                        'frontier_scorer': frontier_scorer,
                        'allocation': allocation,
                        'distance_weight': distance_weight,
                        'info_gain_weight': info_gain_weight,
                        'potential_scale': potential_scale,
                        'gain_scale': gain_scale,
                        'validate_on_costmap': validate_on_costmap,
                        'costmap_max_cost': costmap_max_cost,
                        'goal_pullback': goal_pullback,
                        'hysteresis_radius': hysteresis_radius,
                        'hysteresis_gain': hysteresis_gain,
                        'separation_weight': separation_weight,
                        'separation_radius': separation_radius,
                        'min_goal_distance_overrides': min_goal_overrides,
                        'frontier_clearance_radius': frontier_clearance_radius,
                        'failed_goal_radius': failed_goal_radius,
                        'failed_goal_cooldown': failed_goal_cooldown,
                        'publish_markers': publish_markers,
                        'nav_wait_warn_sec': nav_wait_warn_sec,
                        'tf_wait_warn_sec': tf_wait_warn_sec,
                        'behavior_tree': explore_bt,
                    }])]))
            actions.append(LogInfo(
                msg=f'[multi_robot] frontier_coordinator will start at t={explore_delay}s '
                    f'for {robot_ns_list} (map_topic={frontier_map_topic}, '
                    f'detector={frontier_detector}, scorer={frontier_scorer}, bt={explore_bt})'))
        else:
            explore_ns = robot_namespaces if explorer_backend != 'rrt_explore' else robot_namespaces[:1]
            actions.append(TimerAction(
                period=explore_delay,
                actions=_common.explorer_nodes(
                    explorer_backend, pkg_share,
                    map_topic=frontier_map_topic,
                    namespaces=explore_ns,
                    robot_count=len(robots))))
            actions.append(LogInfo(
                msg=f'[multi_robot] explorer={explorer_backend} will start at t={explore_delay}s '
                    f'for {robot_ns_list} (map_topic={frontier_map_topic})'))

    # Nav2 lifecycle bringup can abort under load (service discovery race); restart such robots.
    actions.append(TimerAction(period=20.0, actions=[Node(
        package='rosnav_bot', executable='nav2_bringup_watchdog.py',
        name='nav2_bringup_watchdog', output='screen',
        parameters=[{'robots': [r['name'] for r in robots], 'use_sim_time': True}])]))

    # ── Fleet management algorithms (optional) ────────────────────────────────
    if fleet_mgmt:
        actions.append(TimerAction(
            period=15.0,
            actions=[
                Node(
                    package='rosnav_bot',
                    executable='mission_server.py',
                    name='mission_server',
                    output='screen',
                    parameters=[{'use_sim_time': True}]),
                Node(
                    package='rosnav_bot',
                    executable='task_allocator.py',
                    name='task_allocator',
                    output='screen',
                    parameters=[{'use_sim_time': True, 'robots': robot_ns_list}]),
                Node(
                    package='rosnav_bot',
                    executable='fleet_health.py',
                    name='fleet_health_monitor',
                    output='screen',
                    parameters=[{'use_sim_time': True}]),
            ] + ([Node(
                    package='rosnav_bot',
                    executable='priority_collision_avoidance.py',
                    name='priority_collision_avoidance',
                    output='screen',
                    parameters=[{'use_sim_time': True, 'robot_namespaces': robot_ns_list}])]
                 if mapf == 'priority' else []) + [
                Node(
                    package='rosnav_bot',
                    executable='deadlock_recovery.py',
                    name='deadlock_recovery',
                    output='screen',
                    parameters=[{'use_sim_time': True, 'robot_namespaces': robot_ns_list}]),
            ]))
        actions.append(LogInfo(
            msg=f'[multi_robot] fleet_mgmt stack will start at t=15s for {robot_ns_list}'))

    actions.append(LogInfo(
        msg=f'[multi_robot] mapf = {mapf} ('
            + ('priority_collision_avoidance runs with fleet_mgmt:=true (default behaviour)'
               if mapf == 'priority' else
               'cbs_planner computes a joint conflict-free plan up front; priority_collision_avoidance NOT started')
            + ')'))
    if mapf == 'cbs':
        if mapf_file_warn:
            actions.append(LogInfo(msg=mapf_file_warn))
        if mapf_goals_json == '[]':
            actions.append(LogInfo(msg='[multi_robot] mapf:=cbs but mapf_goals_json is empty - cbs_planner will '
                                       'idle (set mapf_goals_json or publish std_msgs/Empty to /cbs_planner/plan)'))
        actions.append(TimerAction(period=25.0, actions=[_cbs_planner_node(mapf_goals_json, robot_ns_list)]))
        actions.append(LogInfo(msg=f'[multi_robot] cbs_planner will start at t=25s for {robot_ns_list}; '
                                   'it logs makespan and sum_of_costs when solved'))

    # ── GS keepout costmap filter (optional, fleet-wide) ───────────────────────
    # One shared filter_mask_server + costmap_filter_info_server for the whole
    # fleet — filter_info_topic is an absolute /gs/costmap_filter_info topic,
    # untouched by _common.namespace_nav2_params(), so every robotN's costmaps
    # pick it up without a per-robot instance. See concepts.md §28.
    gs_keepout_mask = LaunchConfiguration('gs_keepout_mask').perform(context).strip()
    if gs_keepout_mask:
        gs_keepout_filter_params = os.path.join(pkg_share, 'config', 'gs_keepout_filter.yaml')
        actions.append(TimerAction(
            period=9.0,
            actions=[
                LogInfo(msg=f'[multi_robot] GS keepout filter ENABLED (fleet-wide) — mask={gs_keepout_mask}'),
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
        ))
    else:
        actions.append(LogInfo(msg='[multi_robot] GS keepout filter disabled (gs_keepout_mask not set).'))

    # ── Dynamic obstacles (optional) ──────────────────────────────────────────
    dynamic_obstacles = int(LaunchConfiguration('dynamic_obstacles').perform(context).strip())
    if dynamic_obstacles > 0:
        do_x = float(LaunchConfiguration('dynamic_obstacle_x').perform(context).strip())
        do_y = float(LaunchConfiguration('dynamic_obstacle_y').perform(context).strip())
        do_axis = LaunchConfiguration('dynamic_obstacle_axis').perform(context).strip()
        do_amplitude = LaunchConfiguration('dynamic_obstacle_amplitude').perform(context).strip()
        do_speed = LaunchConfiguration('dynamic_obstacle_speed').perform(context).strip()
        actions.append(LogInfo(msg=f'[multi_robot] spawning {dynamic_obstacles} dynamic_obstacle(s) '
                                    f'patrolling +-{do_amplitude}m along {do_axis} at {do_speed}m/s'))
        for i in range(dynamic_obstacles):
            do_name = f'dynamic_obstacle_{i + 1}'
            actions += [
                _common.spawn_dynamic_obstacle_node(
                    pkg_share, gazebo_world_name, do_name, do_x + i * 2.0, do_y, 0.3, 0.0),
                _common.dynamic_obstacle_bridge_node(do_name),
                TimerAction(
                    period=5.0,
                    actions=[_common.dynamic_obstacle_driver_node(do_name, do_axis, do_amplitude, do_speed)]),
            ]

    # ── RViz ─────────────────────────────────────────────────────────────────
    if not headless:
        rviz_config = LaunchConfiguration('rviz_config').perform(context).strip()
        rviz_path = os.path.join(pkg_share, 'rviz', rviz_config) if rviz_config else ''
        if not rviz_config and slam_mode != 'multi':
            # no explicit config: generate one for exactly this fleet (any robot_count/names)
            try:
                # RViz Map-display shader workaround: see _common.fleet_rviz_config(map_display=...)
                map_display = LaunchConfiguration('rviz_map_display').perform(context).strip() or 'cloud'
                cfg = _common.fleet_rviz_config(
                    [r['name'] for r in robots], os.path.join(pkg_share, 'rviz', 'multi_robot.rviz'),
                    map_display=map_display)
                if map_display == 'cloud':
                    actions.append(_common.occupancy_cloud_node('/map'))
                    actions.append(LogInfo(msg='[multi_robot] RViz map drawn as PointCloud2 via occupancy_cloud '
                                               '(rviz_map_display:=map restores the stock Map display)'))
                rviz_path = os.path.join(tempfile.mkdtemp(prefix='rosnav_rviz_'), 'fleet.rviz')
                with open(rviz_path, 'w') as f:
                    yaml.safe_dump(cfg, f, sort_keys=False)
                actions.append(LogInfo(msg=f'[multi_robot] generated RViz config for {len(robots)} '
                                           f'robot(s): {rviz_path}'))
            except Exception as exc:  # fall back to the static 2-robot config
                rviz_path = ''
                actions.append(LogInfo(msg=f'[multi_robot] fleet RViz generation failed ({exc}); '
                                           f'using static multi_robot.rviz'))
        if not rviz_path:
            rviz_path = os.path.join(
                pkg_share, 'rviz',
                rviz_config or ('multi_robot_merged.rviz' if slam_mode == 'multi' else 'multi_robot.rviz'))
        actions.append(GroupAction(
            condition=IfCondition(LaunchConfiguration('rviz')),
            actions=[Node(
                package='rviz2',
                executable='rviz2',
                arguments=['-d', rviz_path],
                output='screen')]))

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('rosnav_bot')
    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='cafe',
            description='World name (cafe, hospital, corridor, maze, obstacles) or full path to .world file'),
        DeclareLaunchArgument(
            'world_name', default_value='',
            description='Alias for world:= (same spelling as slam_nav.launch.py); wins when set'),
        DeclareLaunchArgument(
            'map', default_value='',
            description='Pre-built map yaml path. Ignored when explore:=true'),
        DeclareLaunchArgument(
            'rviz', default_value='True', description='Launch RViz'),
        DeclareLaunchArgument(
            'rviz_config', default_value='',
            description='RViz config filename under rviz/. Default auto-picks '
                        'multi_robot_merged.rviz (slam_mode:=multi) or multi_robot.rviz (slam_mode:=single).'),
        DeclareLaunchArgument(
            'rviz_map_display', default_value='cloud',
            description='Generated fleet RViz config only. cloud = draw /map as PointCloud2 (avoids RViz Map '
                        'display GLSL indexed_8bit_image link failure on some Mesa); map = stock Map display'),
        DeclareLaunchArgument(
            'explore', default_value='true',
            description='true = SLAM + frontier exploration (default). '
                        'false = use saved map yaml'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='true = Gazebo server only, no GUI or RViz'),
        DeclareLaunchArgument(
            'explore_localization', default_value='static',
            description='Non-SLAM robots in explore mode: static (fixed map->odom at spawn pose, '
                        'sim only, never stale) or amcl (re-initialises on every SLAM map update).'),
        DeclareLaunchArgument(
            'prebuilt_localization', default_value='amcl',
            description='explore:=false: amcl (default) or static (fixed map->odom at the spawn pose, '
                        'sim only; sidesteps a stale map->odom in the controller)'),
        DeclareLaunchArgument(
            'global_scan', default_value='false',
            description='true = keep the LaserScan source in each robot\'s GLOBAL costmap obstacle layer. '
                        'Default false drops it (planner_server robot-pose freeze; same as slam_nav.launch.py).'),
        DeclareLaunchArgument(
            'local_scan_cloud', default_value='true',
            description='true (default) = feed each robot\'s local costmap an odom-frame cloud from '
                        'scripts/scan_to_odom_cloud.py (avoids the controller_server map->odom '
                        'freeze, same as slam_nav.launch.py local_scan_cloud:=true). '
                        'false = costmap reads /scan directly. NOT yet verified on a live fleet since the default flip.'),
        DeclareLaunchArgument(
            'pulse', default_value='false',
            description='true = attach the optional ros2_pulse probe (LD_PRELOAD, apt '
                        'ros-humble-ros2-pulse) to every process; fleet_health then reads odom/scan '
                        'rates from its logs instead of subscribing. Not installed = warning only.'),
        DeclareLaunchArgument(
            'mapf', default_value='priority',
            description='Multi-robot collision strategy: "priority" (default; reactive priority_collision_avoidance, '
                        'started with fleet_mgmt:=true) or "cbs" (cbs_planner joint conflict-free plan, needs '
                        'mapf_goals_json). No mutex backend exists.'),
        DeclareLaunchArgument(
            'mapf_goals_file', default_value='',
            description='mapf:=cbs goals from a YAML/JSON file ({robot: {start: [x, y], goal: [x, y]}} or the '
                        'mapf_goals_json list). Wins over mapf_goals_json if both are set.'),
        DeclareLaunchArgument(
            'mapf_goals_json', default_value='[]',
            description='mapf:=cbs goals as JSON [{"ns":"robot1","goal_x":2.0,"goal_y":1.0}, ...]'),
        DeclareLaunchArgument(
            'fleet_mgmt', default_value='false',
            description='true = start priority collision avoidance + deadlock recovery nodes'),
        DeclareLaunchArgument(
            'drive_type', default_value='diff',
            description='Fleet-wide drive base: "diff" (default, hand-tuned fleet nav2 params), '
                        '"mecanum" (holonomic) or "ackermann" (car-like steering). '
                        'mecanum/ackermann reuse the single-robot nav2_params_*.yaml, namespaced '
                        'per-robot at launch time — see slam_nav.launch.py for the same drive types.'),
        DeclareLaunchArgument(
            'robot_model', default_value='custom',
            description='Fleet-wide chassis visual skin: "custom" (default, this repo\'s own '
                        'simple box chassis), "mir100" (MiR100-shaped mesh), or "husky" '
                        '(Clearpath Husky A200-shaped mesh) — all scaled to the same footprint, '
                        'visual only. Only supported with drive_type:=diff.'),
        DeclareLaunchArgument(
            'lidar_type', default_value='2d',
            description='Fleet-wide lidar: "2d" (default, LaserScan on /{ns}/scan) or "3d" '
                        '(PointCloud2 on /{ns}/points, gpu_lidar). Only drive_type:=diff.'),
        DeclareLaunchArgument(
            'enable_rgbd', default_value='false',
            description='Fleet-wide RGB-D camera (depth image + /{ns}/camera/depth/points). '
                        'Forced true for slam_algo:=vslam.'),
        DeclareLaunchArgument(
            'lidar3d_height', default_value='0.25',
            description='3D lidar mount height (m), lidar_type:=3d only. Needs >=0.10m '
                        'clearance above the chassis top (z=0.15) to avoid self-hits.'),
        DeclareLaunchArgument(
            'lidar3d_vfov_deg', default_value='10',
            description='3D lidar vertical half-angle in degrees (+/-), lidar_type:=3d only.'),
        DeclareLaunchArgument(
            'controller', default_value='dwb',
            description='Local controller for drive_type:=mecanum: "dwb" (default) or "mppi"; '
                        '"decentral" = per-robot decentral_nav_node.py (any drive type, see decentral_ctrl). '
                        'Humble only — ignored on Jazzy. Ignored for drive_type:=diff (fleet always '
                        'uses its hand-tuned MPPI template) and drive_type:=ackermann (always MPPI).'),
        DeclareLaunchArgument(
            'decentral_ctrl', default_value='vo',
            description='controller:=decentral only: "vo" (sampled velocity obstacle), "mppi_prior" '
                        'or "orca" (true ORCA half-planes + LP) (scripts/decentral_nav_node.py).'),
        DeclareLaunchArgument(
            'decentral_record_dir', default_value='',
            description='controller:=decentral only: directory for <ns>_ticks.jsonl per-tick logs (scripts/tick_replay.py '
                        'replays them offline). Empty = off.'),
        DeclareLaunchArgument(
            'decentral_swarm_leader', default_value='false',
            description='decentral_swarm only: true = dynamic leader (the robot closest to the goal, re-elected '
                        'when it dies or another is >1 m closer); slots anchor on it instead of the centroid.'),
        DeclareLaunchArgument(
            'decentral_swarm', default_value='',
            description='controller:=decentral only: leaderless formation "" (off) | line | wedge | diamond | '
                        'column | circle. No leader: each robot derives the slots from the visible robots.'),
        DeclareLaunchArgument(
            'robot_count', default_value='2',
            description='Number of generated robots when robots_json is empty'),
        DeclareLaunchArgument(
            'robot_layout', default_value='line',
            description='Generated spawn layout: line, grid, or circle'),
        DeclareLaunchArgument(
            'spawn_x', default_value='-2.0',
            description='Base x position for generated robot spawns'),
        DeclareLaunchArgument(
            'spawn_y', default_value='-1.0',
            description='Base y position for generated robot spawns'),
        DeclareLaunchArgument(
            'spawn_z', default_value='0.3',
            description='Spawn z position for generated robot spawns'),
        DeclareLaunchArgument(
            'spawn_yaw', default_value='0.0',
            description='Spawn yaw for generated robot spawns'),
        DeclareLaunchArgument(
            'spawn_spacing', default_value='1.2',
            description='Spacing between generated robot spawns'),
        DeclareLaunchArgument(
            'validate_spawns', default_value='true',
            description='true = parse SDF collisions and relocate spawns out of walls/obstacles'),
        DeclareLaunchArgument(
            'robot_clearance', default_value='0.45',
            description='Minimum spawn clearance from walls/obstacles and other robots'),
        DeclareLaunchArgument(
            'spawn_search_radius', default_value='4.0',
            description='Maximum radius to search when relocating blocked spawns'),
        DeclareLaunchArgument(
            'spawn_search_step', default_value='0.25',
            description='Radial step used when searching for free spawn positions'),
        DeclareLaunchArgument(
            'nav2_start_delay', default_value='10.0',
            description='Base delay before starting robot1 Nav2 in explore mode'),
        DeclareLaunchArgument(
            'amcl_start_delay', default_value='13.0',
            description='Base delay before starting AMCL for non-SLAM robots in explore mode'),
        DeclareLaunchArgument(
            'robot_start_stagger', default_value='6.0',
            description='Additional seconds of AMCL/Nav2 startup delay per robot index'),
        DeclareLaunchArgument(
            'robots_json', default_value='',
            description='Optional exact robot list JSON, e.g. '
                        '\'[{"name":"robot1","x":-2,"y":-1},{"name":"robot2","x":-0.8,"y":-1}]\''),
        DeclareLaunchArgument(
            'follow', default_value='false',
            description='true = convoy mode: robot2..N trail robot1 (leader) at `follow_spacing` m '
                        'via leader_follower.py. Use with explore:=false; drive robot1 with teleop '
                        '(/robot1/cmd_vel) or its own Nav2 goals.'),
        DeclareLaunchArgument(
            'door_zones', default_value='false',
            description='Start door_zone_manager.py. Held robots get a 0.001 m/s speed cap and the '
                        'frontier coordinator will not give them a new goal. Off by default.'),
        DeclareLaunchArgument(
            'door_zones_json',
            default_value='[{"name":"living_door","x":-4.75,"y":1.5,"r":0.8,"approach":2.5}]',
            description='Door zones for door_zones:=true. Default is the house living-room doorway.'),
        DeclareLaunchArgument(
            'cbf', default_value='false',
            description='Per-robot cbf_safety_filter.py between the velocity smoother and /<ns>/cmd_vel. '
                        'Off by default. Needs robot_count >= 2.'),
        DeclareLaunchArgument(
            'follow_spacing', default_value='1.0',
            description='Path distance in metres between consecutive robots when follow:=true.'),
        DeclareLaunchArgument(
            'merge_scans', default_value='false',
            description='true = fuse non-SLAM robots\' scans into unknown /map cells '
                        '(published as /map_fused) so the fleet maps faster than '
                        'robot1 alone. Opt-in; does not touch SLAM or AMCL.'),
        DeclareLaunchArgument(
            'slam_mode', default_value='single',
            description='single = robot1 SLAM + AMCL for other robots; '
                        'multi = each robot runs namespaced SLAM and maps merge to /map_merged'),
        DeclareLaunchArgument(
            'collab_loop_closure', default_value='true',
            description='slam_mode:=multi only. true (default) = run collab_loop_closure, '
                        'correcting inter-robot SLAM drift via correlative grid matching '
                        'before map_merge_known stitches /map_merged. false = static '
                        'known-pose merge only.'),
        DeclareLaunchArgument(
            'slam_algo', default_value='2d',
            description='slam_mode:=multi only. "2d" = per-robot slam_toolbox; '
                        '"3d" = per-robot RTAB-Map lidar; "vslam" = per-robot RTAB-Map '
                        'RGB-D visual SLAM; "cslam" = RTAB occupancy plus Swarm-SLAM '
                        '(needs lidar_type:=3d and the cslam package). OccupancyGrid '
                        'merge is unchanged.'),
        DeclareLaunchArgument(
            'rtabmap_db', default_value='',
            description='slam_algo:=vslam optional DB prefix. Empty = ephemeral (-d). '
                        'Path or stem → per-robot files like <prefix>_robot1.db.'),
        DeclareLaunchArgument(
            'octomap', default_value='false',
            description='slam_algo:=3d|vslam. true sets RTAB-Map Grid/3D:=true per robot so '
                        'each /{ns}/octomap_binary and /{ns}/octomap_full actually populate, '
                        'on top of the same 2D /{ns}/map Nav2 always gets.'),
        DeclareLaunchArgument(
            'allocation', default_value='greedy',
            description='frontier_coordinator robot<->frontier assignment: greedy (default) '
                        'or hungarian (optimal joint assignment over total score).'),
        DeclareLaunchArgument(
            'explorer', default_value='builtin',
            description='When explore:=true: builtin (frontier_coordinator), explore_lite, '
                        'frontier (frontier_exploration_ros2), or rrt (rrt_explore).'),
        DeclareLaunchArgument(
            'frontier_detector', default_value='wfd',
            description='Frontier detector plugin: wfd = reachable wavefront frontiers; '
                        'classic = all free/unknown boundary cells'),
        DeclareLaunchArgument(
            'frontier_scorer', default_value='utility',
            description='Frontier scorer plugin: utility = size/distance tradeoff; '
                        'weighted = info gain minus distance; nearest = closest valid frontier'),
        DeclareLaunchArgument(
            'explore_bt', default_value='explore_nav',
            description='BT XML stem or path passed as NavigateToPose.behavior_tree '
                        'for frontier goals (default explore_nav)'),
        DeclareLaunchArgument(
            'distance_weight', default_value='1.0',
            description='Weighted scorer distance penalty'),
        DeclareLaunchArgument(
            'info_gain_weight', default_value='3.0',
            description='Weighted scorer information gain reward'),
        DeclareLaunchArgument(
            'potential_scale', default_value='3.0',
            description='Utility scorer distance penalty'),
        DeclareLaunchArgument(
            'gain_scale', default_value='1.0',
            description='Utility scorer frontier-size reward'),
        DeclareLaunchArgument(
            'validate_on_costmap', default_value='true',
            description='Reject frontier goals in inflated/lethal Nav2 costmap cells'),
        DeclareLaunchArgument(
            'costmap_max_cost', default_value='1',
            description='Reject costmap OccupancyGrid values >= this (0=free; '
                        'inflation 1-98 — use 1 to stay out of inflation layer)'),
        DeclareLaunchArgument(
            'goal_pullback', default_value='0.55',
            description='Stand back from unknown frontier into free space (m)'),
        DeclareLaunchArgument(
            'hysteresis_radius', default_value='2.0',
            description='Radius for keeping a robot near its current exploration region'),
        DeclareLaunchArgument(
            'slam_watchdog', default_value='true',
            description='Per SLAM robot, restart its slam_toolbox if map->odom goes stale while scans still arrive '
                        '(scan/TF recovery, same node as slam_nav.launch.py)'),
        DeclareLaunchArgument(
            'separation_weight', default_value='0.0',
            description='Soft score penalty (max) for frontiers near another robot\'s goal; 0 = off'),
        DeclareLaunchArgument(
            'separation_radius', default_value='6.0',
            description='Distance (m) over which separation_weight fades to 0'),
        DeclareLaunchArgument(
            'hysteresis_gain', default_value='1.5',
            description='Weighted scorer bonus for current-region continuity'),
        DeclareLaunchArgument(
            'frontier_clearance_radius', default_value='0.55',
            description='Minimum OccupancyGrid clearance around selected frontier goals'),
        DeclareLaunchArgument(
            'failed_goal_radius', default_value='0.75',
            description='Radius for matching recently failed frontier goals'),
        DeclareLaunchArgument(
            'failed_goal_cooldown', default_value='45.0',
            description='Seconds to avoid a frontier area after Nav2 reports failure'),
        DeclareLaunchArgument(
            'publish_markers', default_value='true',
            description='Publish RViz debug markers on /exploration/frontiers'),
        DeclareLaunchArgument(
            'nav_wait_warn_sec', default_value='15.0',
            description='Seconds between frontier coordinator warnings for missing Nav2 action servers'),
        DeclareLaunchArgument(
            'tf_wait_warn_sec', default_value='15.0',
            description='Seconds between frontier coordinator warnings for missing map->base_link TF'),
        DeclareLaunchArgument(
            'dynamic_obstacles', default_value='0',
            description='Number of patrolling dynamic_obstacle models to spawn '
                        '(see models/dynamic_obstacle) for testing Nav2 dynamic-obstacle '
                        'avoidance and obstacle_tracker.py'),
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
            'gs_keepout_mask', default_value='',
            description='Path to a Nav2 costmap-filter-mask yaml produced by '
                        'scripts/gs_mask_from_splat.py (Gaussian-Splat-derived keepout '
                        'zones). Empty (default) = disabled. Started once, fleet-wide — '
                        'every robot costmap listens on the same absolute '
                        '/gs/costmap_filter_info topic. See concepts.md §28.'),
        OpaqueFunction(function=_build_all, args=[pkg_share]),
    ])
