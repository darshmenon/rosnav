#!/usr/bin/env python3
"""Drive a list of waypoints (map frame) with NavigateToPose and log per-goal status + true z if /gt_z is available.

  python3 nav_waypoints.py --ros-args -p use_sim_time:=true -p points:="[x1,y1,x2,y2,...]" -p timeout:=120.0 -p out:=/tmp/wp.json
Used for the ramp_park climb run: points are dense (about 3 m apart) so every goal is already inside the explored map.
"""
import json
import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    n = Node('nav_waypoints')
    for k, d in (('points', [0.0, 0.0]), ('timeout', 120.0), ('out', '/tmp/wp.json')):
        n.declare_parameter(k, d)
    pts = list(n.get_parameter('points').value)
    tmo = float(n.get_parameter('timeout').value)
    tf = Buffer(); TransformListener(tf, n)
    ac = ActionClient(n, NavigateToPose, 'navigate_to_pose')
    ac.wait_for_server()
    # readiness gate: a goal sent before SLAM publishes map->base_link / the first /map 'succeeds' instantly without moving
    from nav_msgs.msg import OccupancyGrid
    have_map = []
    n.create_subscription(OccupancyGrid, '/map', lambda m: have_map.append(1), rclpy.qos.QoSProfile(
        depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL, reliability=rclpy.qos.ReliabilityPolicy.RELIABLE))
    t_wait = n.get_clock().now()
    while rclpy.ok() and (n.get_clock().now() - t_wait).nanoseconds * 1e-9 < 400:
        rclpy.spin_once(n, timeout_sec=0.5)
        if have_map and tf.can_transform('map', 'base_link', rclpy.time.Time()):
            break
    n.get_logger().info(f'ready: map={bool(have_map)} tf={tf.can_transform("map", "base_link", rclpy.time.Time())}')
    res = []
    for i in range(0, len(pts), 2):
        x, y = pts[i], pts[i + 1]
        g = NavigateToPose.Goal()
        g.pose = PoseStamped(); g.pose.header.frame_id = 'map'; g.pose.pose.position.x = x; g.pose.pose.position.y = y
        g.pose.pose.orientation.w = 1.0
        t0 = n.get_clock().now()
        gh = None
        for _try in range(4):  # the accept reply can be lost under load: retry instead of hanging
            fut = ac.send_goal_async(g)
            rclpy.spin_until_future_complete(n, fut, timeout_sec=15.0)
            if fut.done():
                gh = fut.result()
                break
            n.get_logger().warn(f'goal {i // 2}: no accept reply in 15 s, retry {_try + 1}')
        status = 'NO_REPLY' if gh is None else 'REJECTED'
        if gh is not None and gh.accepted:
            rf = gh.get_result_async()
            while rclpy.ok() and not rf.done() and (n.get_clock().now() - t0).nanoseconds * 1e-9 < tmo:
                rclpy.spin_once(n, timeout_sec=0.5)
            if rf.done():
                status = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                          GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(rf.result().status, 'OTHER')
            else:
                gh.cancel_goal_async(); status = 'TIMEOUT'
        try:
            p = tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform.translation
            err = math.hypot(p.x - x, p.y - y); pz = p.z
        except Exception:  # noqa: BLE001
            err = pz = None
        r = dict(i=i // 2, goal=[x, y], status=status, time_s=round((n.get_clock().now() - t0).nanoseconds * 1e-9, 1),
                 final_err_m=None if err is None else round(err, 2), tf_z=None if pz is None else round(pz, 3))
        res.append(r)
        n.get_logger().info(str(r))
        json.dump(res, open(n.get_parameter('out').value, 'w'), indent=1)
    n.get_logger().info(f"SUMMARY {sum(r['status'] == 'SUCCEEDED' for r in res)}/{len(res)} waypoints reached")
    rclpy.shutdown()


if __name__ == '__main__':
    main()
