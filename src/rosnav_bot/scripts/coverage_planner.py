#!/usr/bin/env python3
"""
coverage_planner.py — Boustrophedon (lawnmower) coverage path planner.

Waits for a map (OccupancyGrid), computes a full-coverage sweep over the
free space, and sends the resulting waypoint list to Nav2's FollowWaypoints
action server.

Algorithm
─────────
  1. Receive OccupancyGrid (from SLAM Toolbox or map_server).
  2. Identify FREE cells (value 0) connected to the robot (else the largest
     free area) with clearance ≥ robot_radius from walls.
  3. Sweep the bounding box of free space with horizontal scan lines spaced
     sweep_spacing metres apart, alternating direction (boustrophedon).
  4. Keep only waypoints that land on free + cleared cells.
  5. Send the full list to FollowWaypoints.

Parameters
──────────
  robot_ns          namespace prefix (default: ''). The robot pose is looked up as <ns>/base_link on /tf,
                    or on /<ns>/tf
  sweep_spacing     metres between scan lines  (default: 0.5)
  robot_radius      waypoint clearance from walls in m (default: 0.55, enough to turn on the spot: the
                    footprint reaches 0.52 m from base_link)
  map_topic         (default: /map; with robot_ns: whichever of /<ns>/map and /map arrives first)
  start_from_robot  if true, start at the sweep corner nearest the robot (default: true)
  pose_timeout      seconds to wait for map->base_link before planning without it (default: 5.0)
  action_name       (default: follow_waypoints)

Usage
─────
  ros2 run rosnav_bot coverage_planner.py
  ros2 run rosnav_bot coverage_planner.py --ros-args \\
      -p sweep_spacing:=0.4 -p robot_ns:=robot1
"""

import itertools
import math
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import FollowWaypoints
from tf2_msgs.msg import TFMessage

_MAP_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

try:
    import tf2_ros
    HAS_TF = True
except ImportError:
    HAS_TF = False

try:
    from scipy.ndimage import binary_erosion as _scipy_erosion
    from scipy.ndimage import label as _scipy_label
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False


def _make_pose(x: float, y: float, yaw: float, stamp, frame: str) -> PoseStamped:
    p = PoseStamped()
    p.header.frame_id = frame
    p.header.stamp    = stamp
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def start_nearest(waypoints, x: float, y: float):
    """Start the sweep at whichever of its four corners is nearest (x, y), keeping it a sweep.

    Scan lines may be visited in reverse order and/or each driven the other way (yaw turned
    to match). Ties keep the original order.
    """
    lines = [list(g) for _, g in itertools.groupby(waypoints, key=lambda p: p[1])]
    options = []
    for rows in (lines, lines[::-1]):
        options.append([p for line in rows for p in line])
        options.append([(px, py, math.pi - yaw) for line in rows for px, py, yaw in line[::-1]])
    return min(options, key=lambda o: (o[0][0] - x) ** 2 + (o[0][1] - y) ** 2)


def reachable_free(free, cell=None):
    """Keep one 4-connected free area: the one at (or nearest) cell (row, col), else the largest.

    Free cells walled off from the robot, such as the outside of a building, cannot be driven to.
    """
    labels, count = _scipy_label(free)
    if count <= 1:
        return free
    if cell is None:
        keep = int(np.bincount(labels.ravel())[1:].argmax()) + 1
    else:
        cells = np.argwhere(free)
        r, c = cells[((cells - cell) ** 2).sum(axis=1).argmin()]
        keep = labels[r, c]
    return labels == keep


ROBOT_RADIUS = 0.55   # footprint [0.45, +-0.25] .. [-0.10, +-0.25] turns within 0.52 m of base_link


def map_topics(ns: str, requested: str = '') -> list[str]:
    """Map topics to listen on: the requested one, else the robot's own and the shared /map."""
    if requested:
        return [requested]
    return [f'/{ns}/map', '/map'] if ns else ['/map']


def lookup_pose(sources, map_frame: str):
    """(x, y) from the first (tf buffer, base frame) pair that knows map_frame -> base, else (None, None)."""
    for buf, base in sources:
        try:
            tf = buf.lookup_transform(map_frame, base, rclpy.time.Time())
        except Exception:  # noqa: BLE001 - unknown frame / not connected yet
            continue
        return tf.transform.translation.x, tf.transform.translation.y
    return None, None


class CoveragePlanner(Node):
    def __init__(self):
        super().__init__('coverage_planner')

        self.declare_parameter('robot_ns',         '')
        self.declare_parameter('sweep_spacing',    0.5)
        self.declare_parameter('robot_radius',     ROBOT_RADIUS)
        self.declare_parameter('map_topic',        '')
        self.declare_parameter('start_from_robot', True)
        self.declare_parameter('action_name',      'follow_waypoints')
        self.declare_parameter('pose_timeout',     5.0)

        self.declare_parameter('region_x_min', -1e9)
        self.declare_parameter('region_x_max',  1e9)
        self.declare_parameter('region_y_min', -1e9)
        self.declare_parameter('region_y_max',  1e9)

        ns             = self.get_parameter('robot_ns').value.strip('/')
        self._spacing  = self.get_parameter('sweep_spacing').value
        self._radius   = self.get_parameter('robot_radius').value
        map_topic      = self.get_parameter('map_topic').value
        self._from_bot = self.get_parameter('start_from_robot').value
        action_ns      = self.get_parameter('action_name').value
        self._pose_timeout = self.get_parameter('pose_timeout').value

        self._rx_min   = self.get_parameter('region_x_min').value
        self._rx_max   = self.get_parameter('region_x_max').value
        self._ry_min   = self.get_parameter('region_y_min').value
        self._ry_max   = self.get_parameter('region_y_max').value

        pre = f'/{ns}' if ns else ''

        self._map: OccupancyGrid | None = None
        self._waypoint = None           # last waypoint index logged from feedback

        self._tf_buf = tf2_ros.Buffer()          if HAS_TF else None
        self._tf_lis = tf2_ros.TransformListener(self._tf_buf, self) if HAS_TF else None
        self._ns = ns
        self._ns_tf_buf = None
        if HAS_TF and ns:        # a robot that publishes its own /<ns>/tf
            self._ns_tf_buf = tf2_ros.Buffer()
            self.create_subscription(
                TFMessage, f'/{ns}/tf',
                lambda m: [self._ns_tf_buf.set_transform(t, 'coverage') for t in m.transforms], 100)
            self.create_subscription(
                TFMessage, f'/{ns}/tf_static',
                lambda m: [self._ns_tf_buf.set_transform_static(t, 'coverage') for t in m.transforms],
                QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self._client = ActionClient(self, FollowWaypoints, f'{pre}/{action_ns}')

        self._map_topics = map_topics(ns, map_topic)
        for topic in self._map_topics:
            self.create_subscription(OccupancyGrid, topic, self._map_cb, _MAP_QOS)
        self._no_map_timer = self.create_timer(10.0, self._warn_no_map)

        self.get_logger().info(
            f'CoveragePlanner  ns={ns or "/"}  spacing={self._spacing}m  '
            f'radius={self._radius}m  waiting for map on {" or ".join(self._map_topics)} …')

    # ── Map callback ──────────────────────────────────────────────────────────

    def _warn_no_map(self):
        if self._map is not None:
            self._no_map_timer.cancel()
            return
        self.get_logger().warn(
            f'Still no map on {" or ".join(self._map_topics)}; set map_topic if it is published elsewhere.')

    def _map_cb(self, msg: OccupancyGrid):
        if self._map is not None:
            return          # already planning
        self._map = msg
        self.get_logger().info(
            f'Map received: {msg.info.width}×{msg.info.height} '
            f'res={msg.info.resolution:.3f}m')
        # TF cannot arrive while a callback is blocked, so wait for the robot pose on a timer.
        self._pose_deadline = time.monotonic() + self._pose_timeout
        self._pose_timer = self.create_timer(0.2, self._plan_when_located)

    def _plan_when_located(self):
        if HAS_TF and self._get_robot_pose()[0] is None:
            if time.monotonic() < self._pose_deadline:
                return
            self.get_logger().warn(
                f'No map->base_link transform after {self._pose_timeout:.1f}s: planning without the robot pose '
                '(largest free area, default start corner).')
        self._pose_timer.cancel()
        self._plan_and_send()

    # ── Planning ──────────────────────────────────────────────────────────────

    def _plan_and_send(self):
        waypoints = self._compute_coverage()
        if not waypoints:
            self.get_logger().error('No reachable coverage waypoints found.')
            return

        self.get_logger().info(f'Coverage plan: {len(waypoints)} waypoints.  '
                               'Waiting for FollowWaypoints server …')
        if not self._client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error('FollowWaypoints server not available.')
            return

        now  = self.get_clock().now().to_msg()
        goal = FollowWaypoints.Goal()
        frame = self._map.header.frame_id or 'map'
        goal.poses = [_make_pose(x, y, yaw, now, frame) for x, y, yaw in waypoints]

        self.get_logger().info(f'Sending {len(goal.poses)} poses to FollowWaypoints …')
        future = self._client.send_goal_async(
            goal, feedback_callback=self._feedback_cb)
        future.add_done_callback(self._goal_resp_cb)

    def _compute_coverage(self) -> list[tuple[float, float, float]]:
        msg   = self._map
        info  = msg.info
        res   = info.resolution
        w, h  = info.width, info.height
        ox    = info.origin.position.x
        oy    = info.origin.position.y

        grid  = np.array(msg.data, dtype=np.int8).reshape((h, w))
        free  = (grid == 0)

        robot_x = robot_y = None
        if HAS_TF:
            robot_x, robot_y = self._get_robot_pose()
        if HAS_SCIPY:
            cell = None if robot_x is None else (int((robot_y - oy) // res), int((robot_x - ox) // res))
            free = reachable_free(free, cell)

        # Erode free space by robot_radius to ensure clearance from walls
        r_cells = max(1, int(math.ceil(self._radius / res)))
        struct  = np.ones((2 * r_cells + 1, 2 * r_cells + 1), dtype=bool)
        if HAS_SCIPY:
            padded = _scipy_erosion(free, structure=struct)
        else:
            # Fallback: simple min-filter erosion using numpy sliding windows
            from numpy.lib.stride_tricks import sliding_window_view
            s = 2 * r_cells + 1
            pad = r_cells
            padded_free = np.pad(free, pad, constant_values=False)
            windows = sliding_window_view(padded_free, (s, s))
            padded = windows.all(axis=(-2, -1))

        # Bounding box of navigable cells
        rows, cols = np.where(padded)
        if len(rows) == 0:
            # Fall back to free (no erosion) if erosion kills all cells
            rows, cols = np.where(free)
        if len(rows) == 0:
            return []

        r_min, r_max = int(rows.min()), int(rows.max())
        c_min, c_max = int(cols.min()), int(cols.max())

        # Clip bounding box to assigned region
        ox, oy, res = info.origin.position.x, info.origin.position.y, info.resolution
        c_min = max(c_min, int((self._rx_min - ox) / res))
        c_max = min(c_max, int((self._rx_max - ox) / res))
        r_min = max(r_min, int((self._ry_min - oy) / res))
        r_max = min(r_max, int((self._ry_max - oy) / res))
        if c_min >= c_max or r_min >= r_max:
            self.get_logger().warn('Region is empty — no waypoints.')
            return []

        spacing_cells = max(1, int(round(self._spacing / res)))
        waypoints: list[tuple[float, float, float]] = []

        row = r_min
        left_to_right = True
        while row <= r_max:
            # Collect navigable cells on this scan line
            if len(rows) == len(np.where(padded)[0]):   # padded is valid
                line_cols = [c for c in range(c_min, c_max + 1) if padded[row, c]]
            else:
                line_cols = [c for c in range(c_min, c_max + 1) if free[row, c]]

            if not left_to_right:
                line_cols = list(reversed(line_cols))

            if line_cols:
                prev_c = None
                for c in line_cols:
                    # Only keep one waypoint per spacing_cells interval
                    if prev_c is None or abs(c - prev_c) >= spacing_cells:
                        wx = ox + (c + 0.5) * res
                        wy = oy + (row + 0.5) * res
                        # Yaw: face direction of travel along sweep line
                        yaw = 0.0 if left_to_right else math.pi
                        waypoints.append((wx, wy, yaw))
                        prev_c = c

            left_to_right = not left_to_right
            row += spacing_cells

        if not waypoints:
            return []

        # Optionally start at the sweep corner nearest the robot's current pose
        if self._from_bot and robot_x is not None:
            waypoints = start_nearest(waypoints, robot_x, robot_y)

        return waypoints

    def _get_robot_pose(self):
        sources = [(self._tf_buf, 'base_link')]
        if self._ns:
            prefixed = f'{self._ns}/base_link'
            sources = [(self._tf_buf, prefixed), (self._ns_tf_buf, prefixed),
                       (self._ns_tf_buf, 'base_link')] + sources
        return lookup_pose(sources, (self._map.header.frame_id if self._map else '') or 'map')

    # ── Action callbacks ──────────────────────────────────────────────────────

    def _feedback_cb(self, fb):
        idx = fb.feedback.current_waypoint
        if idx != self._waypoint:       # feedback repeats many times per waypoint
            self._waypoint = idx
            self.get_logger().info(f'Coverage: heading to waypoint {idx + 1}.')

    def _goal_resp_cb(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('Coverage goal rejected.')
            return
        self.get_logger().info('Coverage goal accepted.')
        handle.get_result_async().add_done_callback(self._result_cb)

    def _result_cb(self, future):
        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            missed = list(result.result.missed_waypoints)
            if missed:
                self.get_logger().warn(f'Coverage done. Missed waypoints: {missed}')
            else:
                self.get_logger().info('Coverage complete — all waypoints reached.')
        else:
            self.get_logger().error(f'Coverage failed. Status: {result.status}')
        rclpy.try_shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = CoveragePlanner()
    try:
        try:
            rclpy.spin(node)
        except Exception:  # noqa: BLE001 - a signal can invalidate the context mid-spin
            if rclpy.ok():
                raise
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
