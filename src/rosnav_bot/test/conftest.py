"""Skip test modules whose optional inputs are missing (the minimal CI image, a clone without the local eval/ folder)."""
import importlib.util
import os

collect_ignore = []
_HERE = os.path.dirname(os.path.abspath(__file__))
if importlib.util.find_spec('nav2_simple_commander') is None:
    collect_ignore.append('test_benchmark_goal_loop.py')
if not os.path.exists(os.path.join(_HERE, '..', '..', '..', 'eval', 'score_commit_pilot.py')):
    collect_ignore.append('test_commit_pilot_score.py')
