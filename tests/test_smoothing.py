"""Тести скорочення і трьох режимів згладжування (досліджуваний параметр)."""
import math

import numpy as np
import pytest

from fpv_coursework.planning.astar import create_planner
from fpv_coursework.planning.planner import path_length
from fpv_coursework.planning.smoothing import (
    count_turns, remove_collinear, smooth_path, smoothing_pass, supercover_line,
)

from grid_helpers import make_planning_grid, random_grid, search as run_search


def line_of_sight(traversable):
    """Відрізок вільний, якщо всі клітинки суперпокриття прохідні."""
    h, w = traversable.shape
    return lambda a, b: all(0 <= c < w and 0 <= r < h and traversable[r, c]
                            for c, r in supercover_line(a, b))


def staircase(n):
    """Сходинки (0,0) -> (n,n) кроками вправо-вгору."""
    cells = [(0, 0)]
    for i in range(n):
        cells.append((i + 1, i))
        cells.append((i + 1, i + 1))
    return cells


def sampled_cells(a, b, samples=2000):
    """Клітинки, які відрізок між центрами точно перетинає (щільна вибірка)."""
    (x0, y0), (x1, y1) = (a[0] + 0.5, a[1] + 0.5), (b[0] + 0.5, b[1] + 0.5)
    cells = set()
    for i in range(samples + 1):
        t = i / samples
        cells.add((math.floor(x0 + (x1 - x0) * t), math.floor(y0 + (y1 - y0) * t)))
    return cells


def test_supercover_horizontal():
    assert supercover_line((0, 0), (3, 0)) == [(0, 0), (1, 0), (2, 0), (3, 0)]


def test_supercover_exact_diagonal_includes_both_corner_cells():
    cells = set(supercover_line((0, 0), (2, 2)))
    assert {(1, 0), (0, 1), (2, 1), (1, 2)} <= cells


@pytest.mark.parametrize('end', [(7, 3), (3, 7), (-5, 2), (2, -6), (-4, -9), (6, 0), (0, -4)])
def test_supercover_covers_every_crossed_cell(end):
    cover = supercover_line((0, 0), end)
    assert sampled_cells((0, 0), end) <= set(cover)
    assert cover[0] == (0, 0) and cover[-1] == end
    # без пропусків: кожна наступна клітинка - сусідня (при проході через
    # кут дві додані клітинки сусідять по діагоналі)
    for (c0, r0), (c1, r1) in zip(cover, cover[1:]):
        assert max(abs(c0 - c1), abs(r0 - r1)) == 1


def test_supercover_through_grid_corner_adds_both_cells():
    # (0.5;0.5)-(7.5;3.5) проходить через кут (4;2) сітки
    cells = set(supercover_line((0, 0), (7, 3)))
    assert {(3, 2), (4, 1)} <= cells


def test_remove_collinear():
    assert remove_collinear([(0, 0), (1, 0), (2, 0)]) == [(0, 0), (2, 0)]
    assert remove_collinear([(0, 0), (1, 0), (1, 1), (1, 2)]) == [(0, 0), (1, 0), (1, 2)]
    assert remove_collinear([(0, 0), (0, 0), (1, 0)]) == [(0, 0), (1, 0)]
    assert remove_collinear([(3, 3)]) == [(3, 3)]


def test_count_turns():
    assert count_turns([(0, 0), (5, 0)]) == 0
    assert count_turns([(0, 0), (2, 0), (2, 2)]) == 1
    assert count_turns(staircase(3)) == 5
    # розворот теж зміна напрямку
    assert count_turns([(0, 0), (2, 0), (1, 0)]) == 1


# Нерівні сходинки: після однієї ітерації лишаються вершини не на одній прямій
IRREGULAR = [(0, 0), (1, 0), (1, 1), (4, 1), (4, 2), (5, 2), (5, 5), (9, 5), (9, 6), (10, 6)]


def test_regular_staircase_becomes_straight_after_one_pass():
    traversable = np.ones((10, 10), dtype=bool)
    assert smooth_path(staircase(6), traversable, 'one_pass') == [(0, 0), (6, 6)]


def test_three_modes_on_irregular_staircase():
    traversable = np.ones((10, 12), dtype=bool)
    none = smooth_path(IRREGULAR, traversable, 'none')
    one = smooth_path(IRREGULAR, traversable, 'one_pass')
    full = smooth_path(IRREGULAR, traversable, 'until_stable')
    assert none == IRREGULAR and count_turns(none) == 8
    assert full == [(0, 0), (10, 6)] and count_turns(full) == 0
    assert 2 < len(one) < len(none)
    assert count_turns(full) < count_turns(one) < count_turns(none)
    assert path_length(full) < path_length(one) < path_length(none)


def test_one_pass_does_not_remove_adjacent_vertices():
    # усі відрізки «видимі»: видаляються вершини 1, 3, 5 (не сусідні)
    zigzag = [(0, 0), (1, 5), (2, 0), (3, 7), (4, 1), (5, 9), (6, 0)]
    assert smoothing_pass(zigzag, lambda a, b, c: True) == [(0, 0), (2, 0), (4, 1), (6, 0)]


def test_smoothing_does_not_cut_through_obstacle():
    grid = make_planning_grid('''
        ......
        .##...
        .##...
        ......
    ''')
    traversable = np.isfinite(grid.cost)
    cells = [(0, 0), (0, 1), (0, 2), (0, 3), (1, 3), (2, 3), (3, 3)]
    for mode in ('one_pass', 'until_stable'):
        result = smooth_path(cells, traversable, mode)
        visible = line_of_sight(traversable)
        assert all(visible(a, b) for a, b in zip(result, result[1:]))
        assert result[0] == (0, 0) and result[-1] == (3, 3)


def test_smoothing_does_not_cut_corner_touching_obstacle():
    # відрізок (0,0)-(2,2) проходить рівно через кут клітинки (1,0)
    grid = make_planning_grid('''
        .#.
        ...
        ...
    ''')
    traversable = np.isfinite(grid.cost)
    cells = [(0, 0), (0, 1), (1, 1), (1, 2), (2, 2)]
    result = smooth_path(cells, traversable, 'until_stable')
    assert (0, 0) in result and (2, 2) in result
    assert len(result) > 2


def test_smoothing_does_not_cut_into_unknown_from_known_space():
    grid = make_planning_grid('''
        .....
        .???.
        .....
    ''')
    traversable = np.isfinite(grid.cost)
    # шлях в обхід невідомої зони по відомих клітинках
    cells = [(0, 0), (0, 1), (0, 2), (1, 2), (2, 2), (3, 2), (4, 2)]
    result = smooth_path(cells, traversable, 'until_stable', grid.unknown)
    assert all(not grid.unknown[c[1], c[0]] for a, b in zip(result, result[1:])
               for c in supercover_line(a, b))


def test_smoothing_straightens_inside_unknown_zone():
    grid = make_planning_grid('''
        ????????
        ????????
        ????????
        ????????
    ''')
    traversable = np.isfinite(grid.cost)
    cells = [(0, 0), (1, 0), (1, 1), (2, 1), (2, 2), (5, 2), (5, 3), (7, 3)]
    result = smooth_path(cells, traversable, 'until_stable', grid.unknown)
    assert result == [(0, 0), (7, 3)]


def test_without_unknown_mask_only_obstacles_matter():
    traversable = np.ones((3, 5), dtype=bool)
    cells = [(0, 0), (0, 2), (4, 2)]
    assert smooth_path(cells, traversable, 'until_stable') == [(0, 0), (4, 2)]


def test_invalid_mode():
    with pytest.raises(ValueError):
        smooth_path([(0, 0), (1, 0)], np.ones((1, 2), dtype=bool), 'twice')


@pytest.mark.parametrize('seed', range(15))
def test_modes_on_random_maps(seed):
    """Усі режими: кінці збережено, відрізки вільні, довжина не зростає."""
    rng = np.random.default_rng(seed)
    grid = make_planning_grid(random_grid(rng, 25, 30, 0.2))
    traversable = np.isfinite(grid.cost)
    free = np.argwhere(traversable)
    start, goal = tuple(free[0][::-1]), tuple(free[-1][::-1])
    search = run_search(create_planner('astar'), grid.cost, start, goal)
    if not search.found:
        pytest.skip('no path on this random map')
    visible = line_of_sight(traversable)
    lengths = []
    for mode in ('none', 'one_pass', 'until_stable'):
        result = smooth_path(search.cells, traversable, mode)
        assert result[0] == start and result[-1] == goal
        assert all(visible(a, b) for a, b in zip(result, result[1:]))
        lengths.append(path_length(result))
    assert lengths[0] >= lengths[1] - 1e-9 >= lengths[2] - 2e-9
    # до припинення змін: ще одна ітерація нічого не змінює
    full = smooth_path(search.cells, traversable, 'until_stable')
    assert smooth_path(full, traversable, 'one_pass') == full
