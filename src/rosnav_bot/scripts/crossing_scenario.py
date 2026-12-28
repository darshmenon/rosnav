#!/usr/bin/env python3
"""
crossing_scenario.py - one scripted mover crossing (or walking at) the robot while Nav2 drives to a goal; writes a JSON score.

Run against a headless sim with Nav2 active, localized at the spawn (map frame = robot start frame). The node spawns the
mover, sends NavigateToPose, starts the mover once the robot has driven 0.3 m, and scores until the goal, or timeout.
Both poses are Gazebo ground truth (mover pose topic, robot /ground_truth), so localization error cannot hide a contact.
benchmark_crossing.sh runs seeds and arms. Trial geometry and metrics: crossing_core.py.

  ros2 run rosnav_bot crossing_scenario.py --ros-args -p use_sim_time:=true -p kind:=head_on -p seed:=3 \\
      -p spawn_x:=-3.0 -p out:=/tmp/trial.json
"""
import json
import math
import os
import subprocess
import sys
import tempfile

import rclpy
from geometry_msgs.msg import Pose, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import crossing_core as core  # noqa: E402

NAME = 'crossing_mover'
SETUP_TIMEOUT_S = 40.0     # waiting for the mover pose, the robot pose and Nav2
CMD_FRESH_S = 0.5          # a velocity command older than this no longer counts as driving
START_TOLERANCE_M = 0.4    # the first true pose must be this close to the spawn
SETTLE_S = 2.0             # keep scoring this long after Nav2 ends the goal
TRIGGER_M = 0.3            # the mover starts when the robot has driven this far

_MOVER_SDF_TEMPLATE = f'''<?xml version="1.0"?>
<sdf version="1.8"><model name="{NAME}">
 <link name="link"><gravity>false</gravity>
  <inertial><mass>50</mass><inertia><ixx>3</ixx><iyy>3</iyy><izz>1.6</izz></inertia></inertial>
  <collision name="col"><geometry><cylinder><radius>{core.MOVER_RADIUS}</radius><length>0.6</length></cylinder></geometry></collision>
  <visual name="body"><geometry><cylinder><radius>{core.MOVER_RADIUS}</radius><length>0.6</length></cylinder></geometry>
   <material><ambient>0.85 0.15 0.1 1</ambient><diffuse>0.85 0.15 0.1 1</diffuse></material></visual>
 </link>
 <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
  <link_name>link</link_name></plugin>
 <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
  <publish_model_pose>true</publish_model_pose><publish_nested_model_pose>true</publish_nested_model_pose>
  <publish_link_pose>false</publish_link_pose><publish_visual_pose>false</publish_visual_pose>
  <publish_collision_pose>false</publish_collision_pose><update_frequency>20</update_frequency>
 </plugin>
</model></sdf>'''

# Visual-only upgrade (render_quality:=high): the cylinder visual is swapped for the textured person mesh that ships in
# models/person_standing. The collision cylinder, inertial and plugins are the same bytes; test_render_quality.py checks it.
# Mesh facts read from standing.dae: metres, z up, 1.9 m tall, feet at z = 0, x -0.28..0.27, y -0.25..0.07. Which way it
# faces was NOT checked: PERSON_YAW assumes the front is along the mesh's +y; look at the first still and change it if not.
PERSON_YAW = 1.5708
_CYL_VISUAL = (f'<visual name="body"><geometry><cylinder><radius>{core.MOVER_RADIUS}</radius><length>0.6</length></cylinder></geometry>\n'
               '   <material><ambient>0.85 0.15 0.1 1</ambient><diffuse>0.85 0.15 0.1 1</diffuse></material></visual>')


def person_mesh_path():
    here = os.path.dirname(os.path.realpath(__file__))
    for base in (os.path.join(here, '..', 'models'),):
        p = os.path.realpath(os.path.join(base, 'person_standing', 'meshes', 'standing.dae'))
        if os.path.isfile(p):
            return p
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('rosnav_bot'), 'models', 'person_standing', 'meshes', 'standing.dae')
    except Exception:  # noqa: BLE001
        return 'model://person_standing/meshes/standing.dae'


def mover_sdf(render_quality='off'):
    """The mover model SDF. 'off' (default) is exactly MOVER_SDF; 'high' only replaces the visual with the person mesh."""
    if render_quality in ('', 'off', None):
        return _MOVER_SDF_TEMPLATE
    if render_quality != 'high':
        raise ValueError(f"render_quality must be 'off' or 'high', got {render_quality!r}")
    assert _CYL_VISUAL in _MOVER_SDF_TEMPLATE
    person = (f'<visual name="body"><pose>-0.09 0 -0.30 0 0 {PERSON_YAW}</pose><geometry><mesh>'
              f'<uri>file://{person_mesh_path()}</uri></mesh></geometry></visual>')
    return _MOVER_SDF_TEMPLATE.replace(_CYL_VISUAL, person)


MOVER_SDF = mover_sdf('off')


def world_pose(trial, spawn):
    """Mover start (x, y, yaw) in the Gazebo world for a robot spawned at spawn=(x, y, yaw)."""
    (x, y), (sx, sy, syaw) = trial['start'], spawn
    c, s = math.cos(syaw), math.sin(syaw)
    return sx + c * x - s * y, sy + s * x + c * y, syaw + trial['heading']


def map_xy(wx, wy, spawn):
    sx, sy, syaw = spawn
    c, s = math.cos(syaw), math.sin(syaw)
    return c * (wx - sx) + s * (wy - sy), -s * (wx - sx) + c * (wy - sy)


class Scenario(Node):
    def __init__(self):
        super().__init__('crossing_scenario')
        for k, v in dict(kind='crossing', seed=0, goal_distance=5.0, robot_speed=0.3, timeout=60.0, spawn_x=0.0,
                         spawn_y=0.0, spawn_yaw=0.0, world='empty_room', out='crossing_trial.json', arm='',
                         spawn=True, render_quality='off').items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value
        self.trial = core.make_trial(g('kind'), int(g('seed')), float(g('goal_distance')), float(g('robot_speed')))
        self.timeout, self.out, self.arm = float(g('timeout')), g('out'), g('arm')
        self.spawn = (float(g('spawn_x')), float(g('spawn_y')), float(g('spawn_yaw')))
        self.world, self.do_spawn = g('world'), bool(g('spawn'))
        self.render_quality = str(g('render_quality')).strip().lower() or 'off'
        self.score = core.Score(self.trial['goal'])
        self.mover = None                      # map frame (x, y), Gazebo truth
        self.mover_start = None                # sim time the mover was told to go
        self.sent = self.began = self.nav_status = self.nav_ended = None
        self.first_pose = None
        self.t0 = None
        self.done = False
        self.procs = []
        self.cmd = self.create_publisher(Twist, f'/model/{NAME}/cmd_vel', 10)
        self.create_subscription(Pose, f'/model/{NAME}/pose', self._on_mover, 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.robot = None                      # map frame (x, y, yaw), Gazebo truth
        self.closest = None                    # poses at the smallest gap, to check a contact by hand
        self.create_subscription(Odometry, '/ground_truth', self._on_robot, 10)
        self.command = None                    # (sim time, driving) from the velocity the robot actually receives
        self.create_subscription(Twist, '/cmd_vel_safe', self._on_command, 10)
        if self.do_spawn:
            self._spawn()
        self.create_timer(0.05, self._tick)
        self.get_logger().info(f'trial {json.dumps(self.trial)}')

    def _spawn(self):
        self.procs.append(subprocess.Popen(
            ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
             f'/model/{NAME}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
             f'/model/{NAME}/pose@geometry_msgs/msg/Pose[gz.msgs.Pose'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        path = os.path.join(tempfile.mkdtemp(prefix='crossing_'), NAME + '.sdf')
        with open(path, 'w') as f:
            f.write(mover_sdf(self.render_quality))
        x, y, yaw = world_pose(self.trial, self.spawn)
        r = subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', self.world, '-file', path, '-name', NAME,
                            '-x', f'{x:.3f}', '-y', f'{y:.3f}', '-z', '0.31', '-Y', f'{yaw:.4f}'],
                           capture_output=True, text=True, timeout=30)
        self.get_logger().info(f'spawned mover at world ({x:.2f}, {y:.2f}) rc={r.returncode}')

    def _on_mover(self, pose):
        self.mover = map_xy(pose.position.x, pose.position.y, self.spawn)

    def _on_robot(self, odom):
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.robot = (*map_xy(p.x, p.y, self.spawn), yaw - self.spawn[2])

    def _on_command(self, cmd):
        driving = abs(cmd.linear.x) > core.MOVING_SPEED or abs(cmd.angular.z) > core.MOVING_YAW_RATE
        self.command = (self.get_clock().now().nanoseconds / 1e9, driving)

    def _send_goal(self):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = map(float, self.trial['goal'])
        goal.pose.pose.orientation.w = 1.0
        self.sent = self.nav.send_goal_async(goal)
        self.sent.add_done_callback(self._accepted)

    def _accepted(self, future):
        handle = future.result()
        if not handle.accepted:
            self.finish('goal rejected')
            return
        handle.get_result_async().add_done_callback(lambda f: setattr(self, 'nav_status', f.result().status))

    def _tick(self):
        if self.done:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if now <= 0:
            return                              # sim time not here yet
        self.t0 = now if self.t0 is None else self.t0
        robot = self.robot
        walking = self.mover_start is not None and now - self.mover_start < self.trial['travel'] / self.trial['speed']
        move = Twist()
        move.linear.x = self.trial['speed'] if walking else 0.0
        self.cmd.publish(move)
        if self.sent is None:
            if robot is not None and self.mover is not None and self.nav.server_is_ready():
                self.first_pose = robot
                off = math.hypot(robot[0], robot[1])
                if off > START_TOLERANCE_M:
                    self.finish(f'setup: true start pose is {off:.2f} m from the spawn')
                    return
                self._send_goal()
            elif now - self.t0 > SETUP_TIMEOUT_S:
                self.finish(f'setup: robot pose={robot is not None} mover pose={self.mover is not None} '
                            f'nav2={self.nav.server_is_ready()}')
            return
        if robot is None or self.mover is None:
            return
        self.began = now if self.began is None else self.began
        if self.mover_start is None and math.dist(robot[:2], self.first_pose[:2]) >= TRIGGER_M:
            self.mover_start = now
        driving = self.command is not None and now - self.command[0] < CMD_FRESH_S and self.command[1]
        self.score.add(now, robot, self.mover, driving)
        if core.clearance(robot, self.mover) <= self.score.min_clearance:
            self.closest = {'robot': [round(v, 3) for v in robot], 'mover': [round(v, 3) for v in self.mover],
                            't': round(now - self.began, 2)}
        over = now - self.began > self.timeout
        arrived = self.score.reached_s is not None and (not walking)
        if self.nav_status is not None and self.nav_ended is None:
            self.nav_ended = now
        # Nav2 can report success while the true pose is short of the goal (localization drift): end, score by truth
        ended = self.nav_ended is not None and not walking and now - self.nav_ended > SETTLE_S
        if over or arrived or ended:
            self.finish(None if self.mover_start is not None else 'mover never triggered: the robot did not drive 0.3 m')

    def finish(self, invalid):
        """Write the score. A trial with `invalid` set is reported but excluded from the rates."""
        if self.done:
            return
        self.done = True
        self.cmd.publish(Twist())
        res = dict(arm=self.arm, **self.trial, **self.score.result(self.timeout), nav_status=self.nav_status,
                   valid=invalid is None, invalid_reason=invalid, closest=self.closest,
                   goal_error_m=None if self.robot is None else round(math.dist(self.robot[:2], self.trial['goal']), 2))
        with open(self.out, 'w') as f:
            json.dump(res, f, indent=1)
        self.get_logger().info(f'RESULT {json.dumps(res)}')
        raise SystemExit(0)

    def close(self):
        for p in self.procs:
            p.terminate()


def main():
    rclpy.init()
    node = Scenario()
    try:
        try:
            rclpy.spin(node)
        except Exception:  # noqa: BLE001 - a signal can invalidate the context mid-spin
            if rclpy.ok():
                raise
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
