"""The 3D-lidar RTAB-Map node must remove the ground by height. With RTAB-Map's default normal-based ground
segmentation, the 16-channel lidar's sparse ground rings came out as ghost obstacle arcs in the occupancy grid
(maze run 2026-12-03: 277 wall cells > 0.5 m from any real wall, 189 > 1 m)."""
import os
import re

LAUNCH = os.path.join(os.path.dirname(__file__), '..', 'launch', 'slam_nav.launch.py')


def _lidar3d_block():
    s = open(LAUNCH).read()
    i = s.index("'Grid/Sensor': '0',             # occupancy grid from the lidar cloud")
    j = s.index("'Mem/IncrementalMemory': 'true'", i)
    return s[i:j]


def test_ground_removed_by_height_not_normals():
    b = _lidar3d_block()
    # flat worlds: height-based; terrain worlds deliberately switch normals on (slopes are not obstacles)
    assert re.search(r"'Grid/NormalsSegmentation': 'true' if terrain_world else 'false'", b)
    m = re.search(r"'Grid/MaxGroundHeight': '0\.0' if terrain_world else '([0-9.]+)'", b)
    assert m and 0.03 <= float(m.group(1)) <= 0.15


def test_ground_height_above_lidar_ground_ring_noise_below_obstacles():
    # ground sits at about z=0 in base_link; the lowest obstacle we care about is a 0.15 m chassis-height box
    m = re.search(r"'Grid/MaxGroundHeight': '0\.0' if terrain_world else '([0-9.]+)'", _lidar3d_block())
    assert float(m.group(1)) < 0.15
