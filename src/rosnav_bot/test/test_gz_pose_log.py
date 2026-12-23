import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import gz_pose_log as gp  # noqa: E402

MSG = '''header {
  stamp {
    sec: 12
    nsec: 500000000
  }
}
pose {
  name: "diff_drive"
  id: 8
  position {
    x: 1.5
    z: 0.25
  }
  orientation {
    w: 1
  }
}
pose {
  name: "other"
  position {
    x: 9
  }
}

header {
  stamp {
    nsec: 250000000
  }
}
pose {
  name: "diff_drive"
  position {
    x: 2
  }
}
'''


def test_parse_poses_reads_stamp_and_model_only():
    got = [(t, v) for t, v in gp.parse_poses(MSG.splitlines(True), 'diff_drive') if v is not None]
    assert got == [(12.5, {'px': 1.5, 'pz': 0.25, 'ow': 1.0}), (0.25, {'px': 2.0})]
