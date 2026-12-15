"""Тести A* (варіант 31: 4 сусіди, манхеттенська евристика, вага 1.0) і реєстру."""
import math

import numpy as np
import pytest

from fpv_coursework.planning.astar import AStarPlanner, diagonal, manhattan
from fpv_coursework.planning.registry import create_planner

from grid_helpers import bfs_steps, make_planning_grid, path_cost, random_grid


@pytest.fixture
def planner():
    return create_planner('astar', neighbors=4, heuristic='manhattan', heuristic_weight=1.0)


def assert_valid_4_path(cells, cost, start, goal):
    assert cells[0] == start and cells[-1] == goal
    for (c0, r0), (c1, r1) in zip(cells, cells[1:]):
        assert abs(c0 - c1) + abs(r0 - r1) == 1, 'only 4-neighbour steps allowed'
    for col, row in cells:
        assert math.isfinite(cost[row, col]), 'path enters a blocked cell'


def test_straight_line_on_empty_grid(planner):
    grid = make_planning_grid('''
        ..........
        ..........
    ''')
    result = planner.search(grid.cost, (0, 0), (9, 0))
    assert result.cells == [(c, 0) for c in range(10)]


def test_path_around_wall(planner):
    grid = make_planning_grid('''
        ...#....
        ...#....
        ...#....
        ........
    ''')
    start, goal = (0, 0), (7, 0)
    result = planner.search(grid.cost, start, goal)
    assert result.found
    assert_valid_4_path(result.cells, grid.cost, start, goal)
    # обхід знизу: 3 вниз + 7 вправо + 3 вгору
    assert len(result.cells) - 1 == 13


def test_unreachable_goal(planner):
    grid = make_planning_grid('''
        ....###
        ....#.#
        ....###
    ''')
    result = planner.search(grid.cost, (0, 0), (5, 1))
    assert not result.found
    assert result.cells is None
    assert result.expanded_cells == 12  # усі вільні клітинки зовні


def test_start_equals_goal(planner):
    grid = make_planning_grid('...')
    result = planner.search(grid.cost, (1, 0), (1, 0))
    assert result.cells == [(1, 0)]
    assert result.expanded_cells == 1


@pytest.mark.parametrize('seed', range(20))
def test_optimal_length_matches_bfs(planner, seed):
    rng = np.random.default_rng(seed)
    grid = make_planning_grid(random_grid(rng, 15, 20, p_occupied=0.3))
    traversable = np.isfinite(grid.cost)
    free = np.argwhere(traversable)
    start = tuple(free[0][::-1])
    goal = tuple(free[-1][::-1])
    expected = bfs_steps(traversable, start, goal)
    result = planner.search(grid.cost, start, goal)
    if expected is None:
        assert not result.found
    else:
        assert_valid_4_path(result.cells, grid.cost, start, goal)
        assert len(result.cells) - 1 == expected


@pytest.mark.parametrize('seed', range(20))
def test_optimal_cost_with_unknown_cells_matches_dijkstra(planner, seed):
    rng = np.random.default_rng(100 + seed)
    grid = make_planning_grid(random_grid(rng, 15, 20, 0.2, 0.3), unknown_cost=3.0)
    dijkstra = AStarPlanner(neighbors=4, heuristic='zero', heuristic_weight=0.0)
    free = np.argwhere(np.isfinite(grid.cost))
    start, goal = tuple(free[0][::-1]), tuple(free[-1][::-1])
    a = planner.search(grid.cost, start, goal)
    d = dijkstra.search(grid.cost, start, goal)
    assert a.found == d.found
    if a.found:
        assert path_cost(grid.cost, a.cells) == pytest.approx(path_cost(grid.cost, d.cells))
        assert a.expanded_cells <= d.expanded_cells


def test_unknown_cells_are_avoided_when_cheaper_detour_exists(planner):
    grid = make_planning_grid('''
        ..??..
        ......
    ''', unknown_cost=5.0)
    result = planner.search(grid.cost, (0, 0), (5, 0))
    assert all(not grid.is_unknown(c) for c in result.cells)


def test_unknown_cells_used_when_no_other_way(planner):
    grid = make_planning_grid('''
        ..??..
        ######
    ''', unknown_cost=5.0)
    result = planner.search(grid.cost, (0, 0), (5, 0))
    assert result.found and any(grid.is_unknown(c) for c in result.cells)


def test_astar_expands_fewer_cells_than_dijkstra_on_open_grid(planner):
    grid = make_planning_grid(np.zeros((30, 30), dtype=np.int16))
    dijkstra = create_planner('dijkstra', neighbors=4)
    a = planner.search(grid.cost, (0, 0), (29, 29))
    d = dijkstra.search(grid.cost, (0, 0), (29, 29))
    assert len(a.cells) == len(d.cells)
    assert a.expanded_cells < d.expanded_cells


def test_eight_neighbours_do_not_cut_obstacle_corner():
    grid = make_planning_grid('''
        .#
        #.
    ''')
    planner = create_planner('astar', neighbors=8, heuristic='diagonal')
    assert not planner.search(grid.cost, (0, 0), (1, 1)).found


def test_eight_neighbours_use_diagonal_steps():
    grid = make_planning_grid(np.zeros((5, 5), dtype=np.int16))
    planner = create_planner('astar', neighbors=8, heuristic='diagonal')
    result = planner.search(grid.cost, (0, 0), (4, 4))
    assert len(result.cells) == 5


def test_weighted_astar_is_bounded_suboptimal():
    rng = np.random.default_rng(7)
    grid = make_planning_grid(random_grid(rng, 25, 25, 0.25))
    free = np.argwhere(np.isfinite(grid.cost))
    start, goal = tuple(free[0][::-1]), tuple(free[-1][::-1])
    optimal = create_planner('astar', neighbors=8, heuristic='diagonal')
    weighted = create_planner('astar', neighbors=8, heuristic='diagonal', heuristic_weight=1.5)
    best = optimal.search(grid.cost, start, goal)
    fast = weighted.search(grid.cost, start, goal)
    assert best.found and fast.found
    assert path_cost(grid.cost, fast.cells) <= 1.5 * path_cost(grid.cost, best.cells) + 1e-9


def test_heuristics():
    assert manhattan(3, -4) == 7
    assert diagonal(3, -4) == pytest.approx(4 + (math.sqrt(2) - 1) * 3)


@pytest.mark.parametrize('kwargs', [
    dict(neighbors=6),
    dict(heuristic='chebyshev'),
    dict(heuristic_weight=-1.0),
    dict(neighbors=8, heuristic='manhattan'),
])
def test_invalid_planner_parameters(kwargs):
    with pytest.raises(ValueError):
        AStarPlanner(**kwargs)


def test_registry_creates_variant_a(planner):
    assert isinstance(planner, AStarPlanner)
    assert (planner.neighbors, planner.heuristic_name, planner.weight) == (4, 'manhattan', 1.0)
    assert planner.name == 'A*(n=4, h=manhattan, w=1)'


def test_registry_dijkstra_has_no_heuristic():
    planner = create_planner('dijkstra')
    assert planner.weight == 0.0 and planner.name == 'Dijkstra(n=8)'


def test_registry_unknown_algorithm():
    with pytest.raises(ValueError, match='unknown planning algorithm'):
        create_planner('rrt')
