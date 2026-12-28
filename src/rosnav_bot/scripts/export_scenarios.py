#!/usr/bin/env python3
"""Write the crossing / head_on scenario definitions (crossing_core.make_trial) as one JSON file other simulators can load.

    export_scenarios.py OUT.json [--seeds 30] [--first-seed 0] [--goal-distance 5.0] [--robot-speed 0.3]
rosnav is the source of truth for the numbers; a copy in another repo (isaac-navigation/scenarios/) is checked against this
output by test/test_export_scenarios.py. Pure Python, no ROS. Coordinates: robot start frame, robot at (0, 0) facing +x,
goal at (goal_distance, 0); mover at `start` heading `heading` (rad) at `speed` m/s for `travel` m, then stops.
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import crossing_core as cc  # noqa: E402

SCHEMA = 'crossing_scenarios/1'


def build(seeds=30, first_seed=0, goal_distance=5.0, robot_speed=0.3):
    out = {
        'schema': SCHEMA,
        'source': 'rosnav scripts/crossing_core.py make_trial',
        'frame': 'robot start frame: robot at (0, 0) facing +x, goal at (goal_distance, 0)',
        'robot': {'speed': robot_speed, 'footprint_x_back_x_front_half_width': list(cc.FOOTPRINT)},
        'mover': {'radius': cc.MOVER_RADIUS, 'ignores_robot': True},
        'judge': {'success': 'goal reached in time and no contact that began while the robot was commanded to move',
                  'goal_tolerance_m': 0.35, 'contact_gap_s': cc.CONTACT_GAP_S, 'moving_speed_mps': cc.MOVING_SPEED,
                  'moving_yaw_rate': cc.MOVING_YAW_RATE, 'also_report': ['any_contact', 'frozen_s']},
        'trials': [cc.make_trial(kind, s, goal_distance, robot_speed)
                   for kind in cc.KINDS for s in range(first_seed, first_seed + seeds)],
    }
    return json.loads(json.dumps(out))          # plain JSON types (lists, not tuples), so a file compares equal


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('out')
    ap.add_argument('--seeds', type=int, default=30)
    ap.add_argument('--first-seed', type=int, default=0)
    ap.add_argument('--goal-distance', type=float, default=5.0)
    ap.add_argument('--robot-speed', type=float, default=0.3)
    a = ap.parse_args(argv)
    with open(a.out, 'w') as f:
        json.dump(build(a.seeds, a.first_seed, a.goal_distance, a.robot_speed), f, indent=1)
        f.write('\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
