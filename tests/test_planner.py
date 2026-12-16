"""Тести сітки планування і планувальника (статуси FR-12, метрики табл. 7)."""
import math

import numpy as np
import pytest

from types import SimpleNamespace

from fpv_coursework.mapping.grid import GridGeometry, OCCUPIED, UNKNOWN
from fpv_coursework.mapping.planning_grid import build_planning_grid, expand_to_include
from fpv_coursework.planning.astar import create_planner
from fpv_coursework.planning.planner import (
    MapPlanner, path_length, plan_on_grid as plan_path, PlanningConfig,
)

from grid_helpers import center, make_planning_grid
from test_grid import make_info

WALL_MAP = '''
    ..........
    ..........
    ....#.....
    ....#.....
    ....#.....
    ..........
'''


@pytest.fixture
def planner():
    return create_planner('astar', neighbors=4, heuristic='manhattan', heuristic_weight=1.0)


# --- сітка планування ---

def test_cell_costs():
    grid = make_planning_grid('''
        .?#
    ''', unknown_cost=3.0)
    assert grid.cost.tolist() == [[1.0, 3.0, math.inf]]
    assert grid.unknown.tolist() == [[False, True, False]]


def test_unknown_cells_inside_margin_are_blocked():
    grid = make_planning_grid('''
        ?#?.
    ''', margin=1.0)
    assert grid.cost.tolist() == [[math.inf, math.inf, math.inf, 1.0]]
    assert not grid.unknown.any()


def test_expand_to_include_keeps_world_coordinates():
    data = np.array([[0, 100], [0, 0]], dtype=np.int16)
    geometry = GridGeometry(0.5, 1.0, 2.0, 2, 2)
    expanded, new_geometry = expand_to_include(data, geometry, [(-0.2, 4.1)], padding=0.0)
    # точка на 3 клітинки лівіше і на 3 рядки вище за межі карти
    assert (new_geometry.width, new_geometry.height) == (5, 5)
    assert new_geometry.origin_x == pytest.approx(-0.5)
    assert new_geometry.origin_y == pytest.approx(2.0)
    # перешкода лишилась у тій самій точці світу
    x, y = geometry.cell_to_world(1, 0)
    col, row = new_geometry.world_to_cell(x, y)
    assert expanded[row, col] == OCCUPIED
    assert expanded[4, 0] == UNKNOWN
    assert new_geometry.contains(new_geometry.world_to_cell(-0.2, 4.1))


def test_expand_to_include_noop_when_inside():
    data = np.zeros((4, 4), dtype=np.int16)
    geometry = GridGeometry(1.0, 0.0, 0.0, 4, 4)
    expanded, new_geometry = expand_to_include(data, geometry, [(1.0, 1.0)], padding=1.0)
    assert expanded is data and new_geometry is geometry


def test_escape_path_leaves_safety_margin():
    grid = make_planning_grid('''
        ......
        #.....
        ......
    ''', margin=1.0)
    path = grid.escape_path((1, 1), max_steps=5)
    assert path[0] == (1, 1)
    assert not grid.blocked[path[-1][1], path[-1][0]]
    assert all(grid.blocked[r, c] for c, r in path[:-1])


# --- сервіс планування ---

def test_plan_ok_and_metrics(planner):
    grid = make_planning_grid(WALL_MAP)
    start, goal = center((0, 3)), center((9, 3))
    result = plan_path(planner, grid, start, goal, 'none')
    assert result.ok and result.status == 'ok'
    assert result.points[0] == start and result.points[-1] == goal
    m = result.metrics
    assert m.diagonal_moves == 0  # 4 сусіди
    assert m.expanded_cells > 0
    # режим 'none' не змінює геометрію: довжина = кількість кроків по 1 м
    assert m.path_length_m == pytest.approx(m.straight_moves * 1.0)
    assert m.turns == len(result.points) - 2
    assert m.waypoints == len(result.points)


@pytest.mark.parametrize('mode', ['none', 'one_pass', 'until_stable'])
def test_smoothing_modes_shorten_path(planner, mode):
    grid = make_planning_grid(WALL_MAP)
    result = plan_path(planner, grid, center((0, 0)), center((9, 5)), mode)
    raw = plan_path(planner, grid, center((0, 0)), center((9, 5)), 'none')
    assert result.ok
    assert result.metrics.path_length_m <= raw.metrics.path_length_m + 1e-9


def test_until_stable_shorter_or_equal_than_one_pass(planner):
    grid = make_planning_grid(np.zeros((6, 10), dtype=np.int16))
    start, goal = center((0, 0)), center((9, 5))
    lengths = [plan_path(planner, grid, start, goal, m).metrics.path_length_m
               for m in ('none', 'one_pass', 'until_stable')]
    assert lengths[0] == pytest.approx(14.0)  # 4-зв'язний шлях: 9 + 5
    assert lengths[2] == pytest.approx(math.hypot(9, 5))  # пряма
    assert lengths[0] >= lengths[1] >= lengths[2]


def test_goal_in_obstacle(planner):
    grid = make_planning_grid(WALL_MAP)
    result = plan_path(planner, grid, center((0, 0)), center((4, 3)))
    assert result.status == 'goal_in_obstacle'
    assert not result.ok and result.points == []
    assert 'inside an obstacle' in result.message


def test_goal_in_safety_margin(planner):
    grid = make_planning_grid(WALL_MAP, margin=1.0)
    result = plan_path(planner, grid, center((0, 0)), center((5, 3)))
    assert result.status == 'goal_in_safety_margin'
    assert 'safety margin' in result.message


def test_start_in_obstacle(planner):
    grid = make_planning_grid(WALL_MAP)
    result = plan_path(planner, grid, center((4, 2)), center((0, 0)))
    assert result.status == 'start_in_obstacle'


def test_unreachable_goal(planner):
    grid = make_planning_grid('''
        ...#...
        ...#...
        ...#...
    ''')
    result = plan_path(planner, grid, center((0, 1)), center((6, 1)))
    assert result.status == 'no_path'
    assert result.metrics.expanded_cells == 9
    assert 'no path' in result.message


def test_same_start_and_goal(planner):
    grid = make_planning_grid(WALL_MAP)
    point = center((2, 2))
    result = plan_path(planner, grid, point, point)
    assert result.ok
    assert result.metrics.path_length_m == 0.0
    assert result.metrics.turns == 0


def test_start_within_margin_escapes_first(planner):
    grid = make_planning_grid(WALL_MAP, margin=1.0)
    start = center((3, 3))  # поруч зі стіною, у зоні відступу
    assert grid.blocked[3, 3]
    result = plan_path(planner, grid, start, center((0, 0)))
    assert result.ok
    assert result.points[0] == start


def test_start_trapped_status(planner):
    grid = make_planning_grid('''
        #####.....
        #...#.....
        #...#.....
        #...#.....
        #####.....
        ..........
        ..........
    ''', margin=2.0)
    assert grid.blocked[2, 2] and not grid.occupied[2, 2]
    assert not grid.blocked[6, 8]
    result = plan_path(planner, grid, center((2, 2)), center((8, 6)))
    assert result.status == 'start_trapped'


def test_plan_to_point_outside_original_map_through_unknown(planner):
    data = np.zeros((5, 5), dtype=np.int16)
    geometry = GridGeometry(1.0, 0.0, 0.0, 5, 5)
    goal = (8.5, 2.5)
    grid = build_planning_grid(data, geometry, safety_margin=0.0, unknown_cost=2.0,
                               include_points=[(0.5, 0.5), goal], padding=1.0)
    result = plan_path(planner, grid, (0.5, 0.5), goal)
    assert result.ok
    assert result.metrics.unknown_cells_on_path > 0


def test_point_outside_map_without_expansion(planner):
    grid = make_planning_grid('...')
    result = plan_path(planner, grid, center((0, 0)), (10.0, 0.5))
    assert result.status == 'no_path'
    assert 'outside the map' in result.message


def test_path_length():
    assert path_length([(0, 0), (3, 4), (3, 5)]) == pytest.approx(6.0)
    assert path_length([(1, 1)]) == 0.0


def test_map_planner_on_occupancy_grid_message():
    """Повний шлях з карти-повідомлення: метрики і час планування (з побудовою сітки)."""
    data = np.zeros((20, 20), dtype=np.int16)
    data[5:15, 10] = 100
    msg = SimpleNamespace(info=make_info(0.1, 0.0, 0.0, 20, 20), data=data.ravel().tolist())
    planner = MapPlanner(create_planner(), PlanningConfig(safety_margin=0.2, map_padding=0.0))
    result = planner.plan(msg, (0.55, 1.05), (1.95, 1.05))
    assert result.ok and result.metrics.planning_time_ms > 0
    # обхід був згори; LiDAR-точки закривають прохід згори -> обхід знизу
    assert max(y for _, y in result.points) > 1.5
    lidar = [(1.05, 1.45 + i / 100) for i in range(55)]
    detour = planner.plan(msg, (0.55, 1.05), (1.95, 1.05), lidar)
    assert detour.ok and max(y for _, y in detour.points) < 1.5
    assert len(planner.occupied_points(msg)) == 10
