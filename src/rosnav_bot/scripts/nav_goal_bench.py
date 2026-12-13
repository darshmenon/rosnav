#!/usr/bin/env python3
"""Navigation goal benchmark: N seeded random goals on clear free cells of /map, success rate + efficiency.

Per goal: status (SUCCEEDED / ABORTED / TIMEOUT), sim time taken, straight-line distance, distance actually driven
(map->base_link samples), path efficiency (straight / driven), final distance to goal. Robot is not reset between goals.
A goal counts as SUCCEEDED only if Nav2 says so AND the robot ended within `tol` m of it.

  python3 nav_goal_bench.py --ros-args -p use_sim_time:=true -p n:=10 -p seed:=1 -p timeout:=90.0 -p out:=/tmp/bench.json
"""
import json
import math
import random

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener


def pick_goal(grid, rng, x0, y0, dmin, dmax, clear_m, tries=500):
    """Random goal on a free cell with `clear_m` of obstacle-free, mostly-known space around it, dmin..dmax from (x0, y0). None if no luck."""
    info = grid.info
    a = np.array(grid.data, dtype=np.int16).reshape(info.height, info.width)
    k = int(math.ceil(clear_m / info.resolution))
    for _ in range(tries):
        d = rng.uniform(dmin, dmax)
        th = rng.uniform(-math.pi, math.pi)
        x, y = x0 + d * math.cos(th), y0 + d * math.sin(th)
        i = int((x - info.origin.position.x) / info.resolution)
        j = int((y - info.origin.position.y) / info.resolution)
        if i - k < 0 or j - k < 0 or i + k >= info.width or j + k >= info.height:
            continue
        win = a[j - k:j + k + 1, i - k:i + k + 1]
        if (win >= 50).any():          # any obstacle in the window: not clear
            continue
        if (win == 0).mean() < 0.85:   # mostly known-free (a live SLAM map has unknown specks)
            continue
        k2 = int(math.ceil(2.0 / info.resolution))  # and not at the map edge: the planner refuses goals in unknown space
        i0, i1, j0, j1 = max(i - k2, 0), min(i + k2 + 1, info.width), max(j - k2, 0), min(j + k2 + 1, info.height)
        if (a[j0:j1, i0:i1] < 0).mean() <= 0.25 and (i - k2 >= 0 and j - k2 >= 0 and i + k2 < info.width and j + k2 < info.height):
            return x, y
    return None


class Bench(Node):
    def __init__(self):
        super().__init__('nav_goal_bench')
        for k, v in (('n', 10), ('seed', 1), ('timeout', 90.0), ('tol', 0.5), ('dmin', 2.5), ('dmax', 5.5),
                     ('clear', 0.8), ('out', '')):
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.n, self.timeout, self.tol = int(g('n')), float(g('timeout')), float(g('tol'))
        self.dmin, self.dmax, self.clear, self.out = float(g('dmin')), float(g('dmax')), float(g('clear')), g('out')
        self.rng = random.Random(int(g('seed')))
        self.map = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), tl)
        self.ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform.translation
            return t.x, t.y
        except Exception:  # noqa: BLE001
            return None

    def spin_until(self, cond, wall_timeout=30.0):
        import time
        t = time.time()
        while rclpy.ok() and not cond() and time.time() - t < wall_timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        return cond()

    def run(self):
        self.spin_until(lambda: self.map is not None and self.pose() is not None, 60)
        if not self.ac.wait_for_server(timeout_sec=60):
            self.get_logger().error('navigate_to_pose not available')
            return
        results = []
        for n in range(self.n):
            p0 = self.pose()
            if p0 is None or self.map is None:
                self.get_logger().warn(f'goal {n}: no pose or map yet, skipping')
                continue
            goal_xy = pick_goal(self.map, self.rng, p0[0], p0[1], self.dmin, self.dmax, self.clear)
            if goal_xy is None:
                self.get_logger().warn(f'goal {n}: no clear cell found, skipping')
                continue
            gx, gy = goal_xy
            msg = NavigateToPose.Goal()
            msg.pose.header.frame_id = 'map'
            msg.pose.pose.position.x, msg.pose.pose.position.y = gx, gy
            msg.pose.pose.orientation.w = 1.0
            t0, driven, last = self.now(), 0.0, p0
            fut = self.ac.send_goal_async(msg)
            self.spin_until(fut.done, 20)
            gh = fut.result()
            status = 'REJECTED'
            if gh is not None and gh.accepted:
                res = gh.get_result_async()
                while rclpy.ok() and not res.done() and self.now() - t0 < self.timeout:
                    rclpy.spin_once(self, timeout_sec=0.1)
                    p = self.pose()
                    if p:
                        step = math.hypot(p[0] - last[0], p[1] - last[1])
                        if step < 0.5:  # a bigger single-sample step is a SLAM map correction, not driving
                            driven += step
                        last = p
                if res.done():
                    status = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(res.result().status, 'ABORTED')
                else:
                    status = 'TIMEOUT'
                    gh.cancel_goal_async()
                    self.spin_until(lambda: False, 1.5)
            p1 = self.pose() or p0
            err = math.hypot(gx - p1[0], gy - p1[1])
            straight = math.hypot(gx - p0[0], gy - p0[1])
            ok = status == 'SUCCEEDED' and err <= self.tol
            r = dict(i=n, goal=[round(gx, 2), round(gy, 2)], status=status, success=ok, time_s=round(self.now() - t0, 1),
                     straight_m=round(straight, 2), driven_m=round(driven, 2),
                     efficiency=round(straight / driven, 2) if driven > 0.2 else None, final_err_m=round(err, 2))
            results.append(r)
            self.get_logger().info(str(r))
        ok = [r for r in results if r['success']]
        eff = [r['efficiency'] for r in ok if r['efficiency']]
        summary = dict(goals=len(results), success=len(ok),
                       success_rate=round(len(ok) / max(len(results), 1), 2),
                       median_time_s=sorted(r['time_s'] for r in ok)[len(ok) // 2] if ok else None,
                       median_efficiency=sorted(eff)[len(eff) // 2] if eff else None,
                       statuses={s: sum(1 for r in results if r['status'] == s) for s in {r['status'] for r in results}})
        self.get_logger().info('SUMMARY ' + json.dumps(summary))
        if self.out:
            json.dump(dict(summary=summary, goals=results), open(self.out, 'w'), indent=1)


def main():
    rclpy.init()
    b = Bench()
    b.run()
    b.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
