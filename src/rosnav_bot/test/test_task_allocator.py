"""Hungarian assignment inside task_allocator: checked against brute force."""
import itertools
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
pytest.importorskip('rclpy')
import task_allocator as ta  # noqa: E402


def total(cost, pairs):
    return sum(cost[r][c] for r, c in pairs)


def brute_force(cost):
    n, m = len(cost), len(cost[0])
    return min(sum(cost[r][c] for r, c in enumerate(cols))
               for cols in itertools.permutations(range(m), n))


def test_single_robot_picks_nearest_task():
    cost = [[5.0, 2.0, 9.0]]
    assert ta._hungarian(cost) == [(0, 1)]


def test_square_matrix_known_optimum():
    cost = [[4.0, 1.0, 3.0],
            [2.0, 0.0, 5.0],
            [3.0, 2.0, 2.0]]
    pairs = ta._hungarian(cost)
    assert len(pairs) == 3
    assert total(cost, pairs) == pytest.approx(5.0)


def test_global_optimum_beats_greedy():
    # No ties: the cheapest pair overall is robot 0 -> col 0 (cost 1.0), so
    # greedy takes it and leaves robot 1 only col 1 at cost 10: total 11.
    # The optimum sends robot 0 to col 1 (2.0) and robot 1 to col 0 (1.1): 3.1.
    cost = [[1.0, 2.0],
            [1.1, 10.0]]
    smallest = min(cost[r][c] for r in range(2) for c in range(2))
    assert smallest == cost[0][0]
    greedy = cost[0][0] + cost[1][1]
    pairs = ta._hungarian(cost)
    assert greedy == pytest.approx(11.0)
    assert total(cost, pairs) == pytest.approx(3.1)
    assert sorted(pairs) == [(0, 1), (1, 0)]


def test_fewer_robots_than_tasks_uses_each_row_once():
    cost = [[7.0, 3.0, 8.0, 1.0],
            [2.0, 6.0, 4.0, 5.0]]
    pairs = ta._hungarian(cost)
    assert sorted(r for r, _ in pairs) == [0, 1]
    assert len({c for _, c in pairs}) == 2
    assert total(cost, pairs) == pytest.approx(brute_force(cost))


def test_more_robots_than_tasks_assigns_each_task_once():
    cost = [[9.0, 1.0],
            [2.0, 8.0],
            [3.0, 3.0]]
    pairs = ta._hungarian(cost)
    assert len(pairs) == 2
    assert len({r for r, _ in pairs}) == 2
    assert sorted(c for _, c in pairs) == [0, 1]
    assert total(cost, pairs) == pytest.approx(3.0)


def test_matches_brute_force_on_random_matrices():
    rng = random.Random(7)
    for _ in range(60):
        n = rng.randint(1, 4)
        m = rng.randint(n, 5)
        cost = [[rng.uniform(0.0, 20.0) for _ in range(m)] for _ in range(n)]
        pairs = ta._hungarian(cost)
        assert len(pairs) == n
        assert len({c for _, c in pairs}) == n
        assert total(cost, pairs) == pytest.approx(brute_force(cost))
