"""Тести роздування перешкод на безпечний відступ."""
import itertools
import math

import numpy as np
import pytest

from fpv_coursework.mapping.inflation import (
    FREE, OCCUPIED, UNKNOWN, disk_offsets, grid_from_data, inflate_obstacles,
    occupied_mask,
)

SAFETY_MARGIN = 0.5  # м, базовий відступ варіанта 31


def empty_grid(height=41, width=41, value=FREE):
    return np.full((height, width), value, dtype=np.int16)


def brute_force_inflate(grid, resolution, margin, threshold=65):
    """Еталон: перевірка відстані між усіма парами клітинок."""
    occupied = np.argwhere(grid >= threshold)
    blocked = np.zeros(grid.shape, dtype=bool)
    for r, c in itertools.product(range(grid.shape[0]), range(grid.shape[1])):
        for orow, ocol in occupied:
            if math.hypot(r - orow, c - ocol) * resolution <= margin + 1e-9:
                blocked[r, c] = True
                break
    return blocked


def test_single_obstacle_blocks_disk_of_margin():
    grid = empty_grid()
    grid[20, 20] = OCCUPIED
    blocked = inflate_obstacles(grid, resolution=0.05, safety_margin=SAFETY_MARGIN)
    # 0.5 м = 10 клітинок по осях
    assert blocked[20, 30] and blocked[20, 10] and blocked[30, 20] and blocked[10, 20]
    assert not blocked[20, 31] and not blocked[31, 20]
    # по діагоналі 7 клітинок = 0.495 м всередині, 8 = 0.566 м зовні
    assert blocked[27, 27]
    assert not blocked[28, 28]


def test_number_of_blocked_cells_matches_disk():
    grid = empty_grid()
    grid[20, 20] = OCCUPIED
    blocked = inflate_obstacles(grid, resolution=0.05, safety_margin=SAFETY_MARGIN)
    assert blocked.sum() == len(disk_offsets(SAFETY_MARGIN, 0.05))


def test_disk_offsets_count_radius_one_cell():
    # центр + 4 сусіди (діагональ sqrt(2) > 1)
    assert len(disk_offsets(0.1, 0.1)) == 5


def test_zero_margin_keeps_only_obstacles():
    grid = empty_grid(5, 5)
    grid[2, 3] = OCCUPIED
    blocked = inflate_obstacles(grid, resolution=0.05, safety_margin=0.0)
    assert blocked.sum() == 1 and blocked[2, 3]


def test_empty_map_has_no_blocked_cells():
    assert not inflate_obstacles(empty_grid(), 0.05, SAFETY_MARGIN).any()


def test_unknown_cells_are_not_inflated():
    grid = empty_grid(value=UNKNOWN)
    blocked = inflate_obstacles(grid, 0.05, SAFETY_MARGIN)
    assert not blocked.any()


def test_threshold_decides_what_is_occupied():
    grid = empty_grid(5, 5)
    grid[1, 1] = 64
    grid[3, 3] = 65
    mask = occupied_mask(grid, occupied_threshold=65)
    assert not mask[1, 1] and mask[3, 3]


def test_obstacle_at_edge_does_not_wrap_around():
    grid = empty_grid(20, 20)
    grid[0, 0] = OCCUPIED
    blocked = inflate_obstacles(grid, resolution=0.1, safety_margin=0.3)
    assert blocked[0, 3] and blocked[3, 0]
    # протилежні краї не зачеплені (np.roll дав би тут True)
    assert not blocked[:, -3:].any() and not blocked[-3:, :].any()


def test_margin_larger_than_map():
    grid = empty_grid(3, 4)
    grid[1, 1] = OCCUPIED
    blocked = inflate_obstacles(grid, resolution=0.05, safety_margin=SAFETY_MARGIN)
    assert blocked.all()


def test_wall_becomes_thicker_by_margin_on_both_sides():
    grid = empty_grid(41, 41)
    grid[:, 20] = OCCUPIED  # вертикальна стіна товщиною 1 клітинка
    blocked = inflate_obstacles(grid, resolution=0.05, safety_margin=SAFETY_MARGIN)
    assert blocked[:, 10:31].all()
    assert not blocked[:, :10].any() and not blocked[:, 31:].any()


def test_input_grid_is_not_modified():
    grid = empty_grid(10, 10)
    grid[5, 5] = OCCUPIED
    copy = grid.copy()
    inflate_obstacles(grid, 0.05, SAFETY_MARGIN)
    np.testing.assert_array_equal(grid, copy)


@pytest.mark.parametrize('seed', range(5))
@pytest.mark.parametrize('margin', [0.0, 0.12, 0.5, 2.0])
def test_matches_brute_force(seed, margin):
    rng = np.random.default_rng(seed)
    grid = rng.choice([FREE, OCCUPIED, UNKNOWN, 50, 70], size=(17, 23),
                      p=[0.8, 0.05, 0.1, 0.03, 0.02]).astype(np.int16)
    expected = brute_force_inflate(grid, 0.1, margin)
    actual = inflate_obstacles(grid, resolution=0.1, safety_margin=margin)
    np.testing.assert_array_equal(actual, expected)


def test_grid_from_data_row_major():
    data = [0, 1, 2,
            3, 4, 5]
    grid = grid_from_data(data, width=3, height=2)
    assert grid.shape == (2, 3)
    assert grid[1, 0] == 3  # row 1 (y), col 0 (x)


def test_grid_from_data_wrong_size_raises():
    with pytest.raises(ValueError):
        grid_from_data([0, 0, 0], width=2, height=2)


@pytest.mark.parametrize('kwargs', [
    dict(resolution=0.0, safety_margin=0.5),
    dict(resolution=0.05, safety_margin=-0.1),
    dict(resolution=0.05, safety_margin=0.5, occupied_threshold=0),
    dict(resolution=0.05, safety_margin=0.5, occupied_threshold=101),
])
def test_invalid_arguments_raise(kwargs):
    grid = empty_grid(5, 5)
    grid[2, 2] = OCCUPIED
    with pytest.raises(ValueError):
        inflate_obstacles(grid, **kwargs)


@pytest.mark.parametrize('kwargs', [
    dict(resolution=0.0, safety_margin=0.5),
    dict(resolution=0.05, safety_margin=-0.1),
])
def test_invalid_arguments_raise_on_empty_map(kwargs):
    with pytest.raises(ValueError):
        inflate_obstacles(empty_grid(5, 5), **kwargs)


def test_non_2d_grid_raises():
    with pytest.raises(ValueError):
        inflate_obstacles(np.zeros(5), 0.05, 0.5)
