"""Skip test modules whose optional ROS packages are not installed (e.g. the minimal CI image)."""
import importlib.util

collect_ignore = []
if importlib.util.find_spec('nav2_simple_commander') is None:
    collect_ignore.append('test_benchmark_goal_loop.py')
