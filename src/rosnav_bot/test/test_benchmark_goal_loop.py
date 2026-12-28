"""benchmark.py goal loop against a scripted stand-in for BasicNavigator.

One process, no Gazebo or Nav2: a real rclpy node for the benchmark and for the stub, with
nothing published. Covers goal_timeout_sec and max_infra_failures, and that the defaults
keep the old behaviour.
"""
import importlib
import json
import os
import sys

import pytest
import rclpy
from nav2_simple_commander.robot_navigator import TaskResult
from rclpy.node import Node

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
bm = importlib.import_module('benchmark')

GOALS = 'waypoints:\n' + ''.join('  - [%d, 0, 0]\n' % i for i in range(1, 5))


class StubNav(Node):
    """Each goal follows its script: 'ok', 'fail', 'hang' (never finishes) or 'reject'."""

    def __init__(self, script):
        super().__init__('stub_nav')
        self.script, self.n, self.cur = list(script), -1, None
        self.cancelled = 0
        self.hook = None          # called with the goal number when a goal is sent

    def waitUntilNav2Active(self, localizer=None):
        pass

    def _waitForNodeToActivate(self, name):
        pass

    def info(self, msg):
        pass

    def goToPose(self, goal):
        self.n += 1
        self.cur, self._cancelled = self.script[self.n], False
        if self.hook:
            self.hook(self.n)
        return self.cur != 'reject'

    def isTaskComplete(self):
        return self.cur in ('ok', 'fail', 'reject') or self._cancelled

    def cancelTask(self):
        self.cancelled += 1
        self._cancelled = True

    def getFeedback(self):
        return None

    def getResult(self):
        if self._cancelled:
            return TaskResult.CANCELED
        return TaskResult.SUCCEEDED if self.cur == 'ok' else TaskResult.FAILED


def run_bench(tmp_path, script, *params, hook=None, setup=None):
    goals = tmp_path / 'goals.yaml'
    goals.write_text(GOALS)
    args = ['--ros-args', '-p', f'goals_file:={goals}', '-p', f'out_dir:={tmp_path}',
            '-p', 'label:=t']
    for p in params:
        args += ['-p', p]
    rclpy.init(args=args)
    try:
        node = bm.NavBenchmark()
        if setup:
            setup(node)
        stub = StubNav(script)
        if hook:
            stub.hook = lambda n: hook(node, n)
        node.run(navigator=stub)
        return json.loads((tmp_path / 't_nav.json').read_text()), stub
    finally:
        rclpy.shutdown()


def test_defaults_unchanged(tmp_path):
    rep, stub = run_bench(tmp_path, ['ok', 'fail', 'ok', 'ok'])
    assert [r['success'] for r in rep['runs']] == [True, False, True, True]
    assert [r['seed'] for r in rep['runs']] == [0, 1, 2, 3]
    assert not any(r['timed_out'] or r.get('invalid') for r in rep['runs'])
    assert rep['goals_total'] == 4 and rep['goals_invalid'] == 0 and stub.cancelled == 0


def test_goal_timeout_cancels_and_counts_failure(tmp_path):
    rep, stub = run_bench(tmp_path, ['ok', 'hang', 'ok', 'ok'], 'goal_timeout_sec:=0.5')
    runs = rep['runs']
    assert [r['success'] for r in runs] == [True, False, True, True]
    assert [r['timed_out'] for r in runs] == [False, True, False, False]
    assert stub.cancelled == 1
    assert rep['goals_total'] == 4 and rep['goals_invalid'] == 0  # a timeout is a real failure


def test_infra_failures_mark_rest_invalid(tmp_path):
    rep, stub = run_bench(tmp_path, ['ok', 'reject', 'reject', 'ok'], 'max_infra_failures:=2')
    runs = rep['runs']
    assert len(runs) == 4 and stub.n == 2          # the 4th goal was never sent
    # the two rejected goals (the streak) and the never-sent one are invalid, not failures
    assert [bool(r.get('invalid')) for r in runs] == [False, True, True, True]
    assert runs[3]['seed'] == 3 and 'not attempted' in runs[3]['invalid_reason']
    assert rep['goals_total'] == 1 and rep['goals_invalid'] == 3
    assert rep['success_rate'] == 1.0   # rate is over the valid goal only


def test_infra_streak_resets_after_an_accepted_goal(tmp_path):
    rep, stub = run_bench(tmp_path, ['reject', 'ok', 'reject', 'ok'], 'max_infra_failures:=2')
    assert stub.n == 3                         # all four goals sent: the streak never reached 2
    assert not any(r.get('invalid') for r in rep['runs'])
    assert [r['success'] for r in rep['runs']] == [False, True, False, True]


def _touch(node, n):
    """Goal 1 hits a wall twice (two separate touches), goal 2 once; goal 0 only rolls."""
    from types import SimpleNamespace as NS
    wall = NS(contacts=[NS(collision1=NS(name='bot::base'), collision2=NS(name='wall::c'))])
    floor = NS(contacts=[NS(collision1=NS(name='bot::wheel'), collision2=NS(name='ground_plane::c'))])
    t = 100.0 * (n + 1)
    node._collisions.feed(t, floor)
    for k in range({1: 2, 2: 1}.get(n, 0)):
        node._collisions.feed(t + 5 * k, wall)


def test_collisions_off_by_default(tmp_path):
    rep, _ = run_bench(tmp_path, ['ok', 'ok', 'ok', 'ok'])
    assert [r['collisions'] for r in rep['runs']] == [None] * 4


def test_collisions_counted_per_goal_without_changing_success(tmp_path):
    rep, _ = run_bench(tmp_path, ['ok', 'ok', 'ok', 'ok'], 'contacts_topic:=/contacts', hook=_touch)
    assert [r['collisions'] for r in rep['runs']] == [0, 2, 1, 0]
    assert all(r['success'] for r in rep['runs'])          # count only, max_collisions is off


def test_max_collisions_turns_a_goal_into_a_failure_not_invalid(tmp_path):
    rep, _ = run_bench(tmp_path, ['ok', 'ok', 'ok', 'ok'], 'contacts_topic:=/contacts',
                       'max_collisions:=1', hook=_touch)
    assert [r['success'] for r in rep['runs']] == [True, False, True, True]
    assert not any(r.get('invalid') for r in rep['runs'])
    assert rep['goals_total'] == 4 and rep['goals_invalid'] == 0


def _at(xy, amcl=None):
    def setup(node):
        node._gt_map_xy = xy
        if amcl is not None:
            node._map_pose_xy = lambda: amcl
    return setup


def test_spawn_mismatch_marks_every_trial_invalid_and_sends_nothing(tmp_path):
    # AMCL says (0, 0), ground truth (via the spawn parameters) says 3.35 m away: the hospital case.
    rep, stub = run_bench(tmp_path, ['ok'] * 4, 'spawn_check_m:=1.0', 'settle_s:=0.3',
                          setup=_at((3.0, 1.5), amcl=(0.0, 0.0)))
    assert stub.n == -1                                  # no goal was sent
    assert len(rep['runs']) == 4 and all(r['invalid'] for r in rep['runs'])
    assert 'spawn mismatch' in rep['runs'][0]['invalid_reason']
    assert rep['goals_total'] == 0 and rep['goals_invalid'] == 4


def test_matching_spawn_runs_normally(tmp_path):
    rep, stub = run_bench(tmp_path, ['ok'] * 4, 'spawn_check_m:=1.0', 'settle_s:=0.3',
                          setup=_at((0.2, 0.0), amcl=(0.0, 0.0)))
    assert stub.n == 3 and not any(r.get('invalid') for r in rep['runs'])


def test_spawn_check_off_by_default(tmp_path):
    # Without spawn_check_m the old per-goal check does the work (slower: it waits settle_s for each goal).
    rep, stub = run_bench(tmp_path, ['ok'] * 4, 'settle_s:=0.2', setup=_at((3.0, 1.5), amcl=(0.0, 0.0)))
    assert stub.n == -1 and all(r['invalid'] for r in rep['runs'])
    assert all('start localization error' in r['invalid_reason'] for r in rep['runs'])
    assert not any('spawn mismatch' in r['invalid_reason'] for r in rep['runs'])


def test_instant_false_success_is_invalid_not_failure(tmp_path):
    # Nav2 says SUCCEEDED at once, the robot (ground truth) sits at the origin and never moves.
    rep, _ = run_bench(tmp_path, ['ok', 'fail', 'ok', 'ok'], 'instant_success_s:=1.0',
                       setup=_at((0.0, 0.0)))
    runs = rep['runs']
    assert [bool(r.get('invalid')) for r in runs] == [True, False, True, True]
    assert runs[0]['instant_false_success'] and 'instant false success' in runs[0]['invalid_reason']
    assert runs[1]['success'] is False and not runs[1]['instant_false_success']   # a plain failure stays one
    assert rep['goals_total'] == 1 and rep['goals_invalid'] == 3


def test_instant_guard_off_by_default_keeps_it_a_failure(tmp_path):
    rep, _ = run_bench(tmp_path, ['ok'] * 4, setup=_at((0.0, 0.0)))
    assert not any(r.get('invalid') for r in rep['runs'])
    assert [r['success'] for r in rep['runs']] == [False] * 4      # error > 0.5 m downgrades it, as before


def test_fast_success_near_the_goal_is_not_flagged(tmp_path):
    rep, _ = run_bench(tmp_path, ['ok', 'ok', 'ok', 'ok'], 'instant_success_s:=1.0',
                       setup=_at((0.9, 0.0)))   # goal 0 is (1, 0): already there
    assert rep['runs'][0]['success'] is True and not rep['runs'][0].get('invalid')


def test_two_instant_successes_in_a_row_stop_the_run(tmp_path):
    rep, stub = run_bench(tmp_path, ['ok'] * 4, 'instant_success_s:=1.0', 'max_infra_failures:=2',
                          setup=_at((0.0, 0.0)))
    assert stub.n == 1 and all(r['invalid'] for r in rep['runs']) and len(rep['runs']) == 4
