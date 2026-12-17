"""A* (4 сусіди, манхеттенська), згладжування і планувальник за картою."""
import math

import numpy as np
import pytest

from conftest import map_msg, params
from fpv_coursework.astar import astar
from fpv_coursework.planner import check_planner, plan
from fpv_coursework.smoothing import count_turns, remove_collinear, smooth_path, supercover_line

WALL = np.ones((5, 5))
WALL[1:, 2] = math.inf          # стіна в стовпці 2, прохід лише в рядку 0
MAP = map_msg(['..........'] * 3 + ['....#.....'] * 4)   # стіна x = 4, прохід угорі


def assert_4_connected(cells, cost):
    assert all(abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1 for a, b in zip(cells, cells[1:]))
    assert all(cost[r, c] < math.inf for c, r in cells)


@pytest.mark.parametrize('weight', [1.0, 0.0, 2.0])   # A*, Dijkstra, Weighted A*
def test_astar_goes_around_wall(weight):
    cells, expanded = astar(WALL, (0, 4), (4, 4), weight)
    assert cells[0] == (0, 4) and cells[-1] == (4, 4) and expanded > 0
    assert_4_connected(cells, WALL)
    if weight <= 1.0:
        assert len(cells) == 13     # найкоротший: 4 вниз, 4 вбік, 4 вгору


def test_astar_prefers_cheaper_detour_over_unknown_cells():
    cost = np.ones((3, 5))
    cost[1, 1:4] = 3.0              # невідомі клітинки на прямій
    cells, _ = astar(cost, (0, 1), (4, 1))
    assert len(cells) == 7 and all(cost[r, c] == 1.0 for c, r in cells)


def test_astar_start_is_goal_and_unreachable():
    assert astar(WALL, (1, 1), (1, 1)) == ([(1, 1)], 1)
    enclosed = np.ones((3, 3))
    enclosed[:, 1] = math.inf
    assert astar(enclosed, (0, 0), (2, 0))[0] is None


def test_supercover_and_collinear_points():
    assert {(1, 0), (0, 1)} <= set(supercover_line((0, 0), (2, 2)))   # через кут - обидві
    path = [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)]
    assert remove_collinear(path) == [(0, 0), (2, 0), (2, 2)] and count_turns(path) == 1
    assert remove_collinear([(0, 0)]) == [(0, 0)] and count_turns([(0, 0), (1, 0)]) == 0


def test_three_smoothing_modes_on_irregular_stairs():
    stairs = [(0, 0), (1, 0), (2, 0), (3, 0), (3, 1), (4, 1), (4, 2), (4, 3), (5, 3), (6, 3),
              (6, 4), (7, 4), (8, 4), (9, 4), (9, 5), (9, 6)]
    free, unknown = np.ones((7, 10), bool), np.zeros((7, 10), bool)
    assert [smooth_path(stairs, free, unknown, m) for m in ('one_pass', 'until_stable')] == [
        [(0, 0), (3, 1), (4, 3), (6, 4), (9, 6)], [(0, 0), (9, 6)]]
    assert count_turns(smooth_path(stairs, free, unknown, 'none')) == 7


def test_smoothing_keeps_corner_near_obstacle_and_unknown_area():
    path = [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)]
    free, unknown = np.ones((3, 3), bool), np.zeros((3, 3), bool)
    free[1, 1] = False                 # кут перешкоди на діагоналі
    assert len(smooth_path(path, free, unknown, 'until_stable')) == 3
    free[1, 1], unknown[1:, :2] = True, True   # діагональ - через невідомі клітинки
    assert len(smooth_path(path, free, unknown, 'until_stable')) == 3


def test_plan_and_metrics():
    points, m, error = plan(MAP, (0.5, 0.5), (9.5, 0.5), params())
    assert error is None and points[0] == (0.5, 0.5) and points[-1] == (9.5, 0.5)
    assert 9.0 < m.path_length_m < m.straight_moves == 17   # згладжування скорочує шлях A*
    assert m.turns == 2 and m.diagonal_moves == 0 and m.unknown_cells_on_path == 0
    assert m.expanded_cells > 0 and m.planning_time_ms > 0


def test_start_inside_safety_margin_escapes_first():
    points, _, error = plan(MAP, (3.5, 0.5), (9.5, 0.5), params(safety_margin=1.0))
    assert error is None and points[0] == (3.5, 0.5) and points[1][0] < 3.5


@pytest.mark.parametrize('rows, start, goal, margin, message', [
    (MAP.rows, (4.5, 0.5), (9.5, 0.5), 0.0, 'start (4.50; 0.50) is inside an obstacle'),
    (MAP.rows, (0.5, 0.5), (4.5, 1.5), 0.0, 'inside an obstacle or its safety margin'),
    (MAP.rows, (0.5, 0.5), (3.5, 0.5), 1.0, 'inside an obstacle or its safety margin'),
    (['###.......', '#.#.......', '###.......'], (1.5, 1.5), (8.5, 1.5), 1.0, 'no path'),
    (['.....###..', '.....#.#..', '.....###..'], (0.5, 0.5), (6.5, 1.5), 0.0, 'no path'),
])
def test_no_path_reasons(rows, start, goal, margin, message):
    points, _, error = plan(map_msg(rows), start, goal, params(safety_margin=margin))
    assert points is None and message in error


def test_planner_parameters_from_yaml():
    assert check_planner(params()) == 'A* (w=1)'
    assert check_planner(params(heuristic_weight=2.0)) == 'Weighted A* (w=2)'
    assert check_planner(params(heuristic_weight=0.0)) == 'Dijkstra'
    for wrong in ({'neighbors': 8}, {'heuristic': 'diagonal'}, {'heuristic_weight': -1.0},
                  {'smoothing': 'twice'}):
        with pytest.raises(ValueError):
            check_planner(params(**wrong))
