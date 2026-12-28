#!/usr/bin/env python3
"""Tracked fraction and lost-tracking events from a recorded /track_quality topic.

  /usr/bin/python3 track_quality_report.py BAG_DIR [--topic /track_quality] [--json]

Put the numbers next to the lidar vs camera map scores: a run that mapped well but lost tracking 40 times
is not the same as one that never did. Needs rosbag2_py (use /usr/bin/python3 after sourcing ROS).
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from trackability_core import track_summary  # noqa: E402


def read_series(bag, topic):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import Float32
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('', ''))
    vals, ts = [], []
    while r.has_next():
        name, data, t = r.read_next()
        if name == topic:
            vals.append(deserialize_message(data, Float32).data)
            ts.append(t * 1e-9)
    return vals, ts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--topic', default='/track_quality')
    ap.add_argument('--json', action='store_true')
    a = ap.parse_args()
    vals, ts = read_series(a.bag, a.topic)
    r = track_summary(vals, ts)
    if r is None:
        print(f'no {a.topic} messages in {a.bag} (was feature_viz:=true or trackability:=true on, and recorded?)')
        return 1
    print(json.dumps(r) if a.json else
          f"{r['samples']} samples: tracked {r['tracked_pct']:.0f}%, lost {r['lost_pct']:.0f}%, "
          f"{r['lost_events']} lost events, longest {r['longest_lost']:.1f} s")
    return 0


if __name__ == '__main__':
    sys.exit(main())
