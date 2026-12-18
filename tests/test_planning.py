"""A* (4 сусіди, манхеттенська), згладжування і планувальник за картою."""
import math

import numpy as np
import pytest

from conftest import map_msg, params
from fpv_coursework.astar import astar
from fpv_coursework.planner import check_planner, plan
from fpv_coursework.smoothing import count_turns, smooth_path, supercover_line

WALL = np.ones((5, 5))
WALL[1:, 2] = math.inf          # стіна в стовпці 2, прохід лише в рядку 0
MAP = map_msg(['..........'] * 3 + ['....#.....'] * 4)   # стіна x = 4, прохід угорі


@pytest.mark.parametrize('weight', [1.0, 0.0, 2.0])   # A*, Dijkstra, Weighted A*
def test_astar_goes_around_wall(weight):
    cells, expanded = astar(WALL, (0, 4), (4, 4), weight)
    assert cells[0] == (0, 4) and cells[-1] == (4, 4) and expanded > 0
    assert all(abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1 for a, b in zip(cells, cells[1:]))
    assert len(cells) == 13 or weight > 1.0     # найкоротший: 4 вниз, 4 вбік, 4 вгору
    assert astar(WALL, (1, 1), (1, 1), weight) == ([(1, 1)], 1)   # старт = ціль


def test_smoothing_modes_and_corner_near_obstacle():
    stairs = [(0, 0), (1, 0), (2, 0), (3, 0), (3, 1), (4, 1), (4, 2), (4, 3), (5, 3), (6, 3)]
    free, unknown = np.ones((4, 7), bool), np.zeros((4, 7), bool)
    assert count_turns(smooth_path(stairs, free, unknown, 'none')) == 4
    assert len(smooth_path(stairs, free, unknown, 'one_pass')) == 4
    assert smooth_path(stairs, free, unknown, 'until_stable') == [(0, 0), (6, 3)]
    assert {(1, 0), (0, 1)} <= set(supercover_line((0, 0), (2, 2)))   # через кут - обидві
    free[1, 1] = False                 # кут перешкоди на діагоналі - вершину не прибрано
    assert len(smooth_path([(0, 0), (2, 0), (2, 2)], free, unknown, 'until_stable')) == 3


def test_plan_metrics_and_start_in_safety_margin():
    points, m, error = plan(MAP, (0.5, 0.5), (9.5, 0.5), params())
    assert error is None and points[0] == (0.5, 0.5) and points[-1] == (9.5, 0.5)
    assert 9.0 < m.path_length_m < m.straight_moves == 17 and m.turns == 2
    points, _, error = plan(MAP, (3.5, 0.5), (9.5, 0.5), params(safety_margin=1.0))
    assert error is None and points[1][0] < 3.5     # спершу виходить із зони відступу


def test_no_path_reasons_and_wrong_parameters():
    error = plan(MAP, (4.5, 0.5), (8.5, 1.5), params())[2]
    assert 'start (4.50; 0.50) is inside an obstacle' in error
    box = map_msg(['###.......', '#.#.......', '###.......'])     # A* не знаходить шляху
    points, _, error = plan(box, (1.5, 1.5), (8.5, 1.5), params())
    assert points is None and error.startswith('no path')
    assert check_planner(params(heuristic_weight=0.0)) == 'Dijkstra'
    for wrong in ({'neighbors': 8}, {'heuristic_weight': -1.0}, {'smoothing': 'twice'}):
        with pytest.raises(ValueError):
            check_planner(params(**wrong))
