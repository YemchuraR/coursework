"""Тести перетворення метри <-> клітинки (формули 5-6 методички)."""
from types import SimpleNamespace
import math

import pytest

from fpv_coursework.mapping.grid import GridGeometry


def make_info(resolution=0.05, x=-10.0, y=-5.0, width=400, height=200, yaw=0.0):
    orientation = SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    position = SimpleNamespace(x=x, y=y, z=0.0)
    return SimpleNamespace(
        resolution=resolution, width=width, height=height,
        origin=SimpleNamespace(position=position, orientation=orientation),
    )


@pytest.fixture
def geometry():
    return GridGeometry(resolution=0.1, origin_x=-1.0, origin_y=-2.0, width=30, height=40)


def test_origin_is_corner_of_cell_zero(geometry):
    assert geometry.world_to_cell(-1.0, -2.0) == (0, 0)


def test_formula_floor(geometry):
    # col = floor((0.37 + 1.0) / 0.1) = 13, row = floor((0.05 + 2.0) / 0.1) = 20
    assert geometry.world_to_cell(0.37, 0.05) == (13, 20)


def test_point_on_cell_edge_belongs_to_next_cell(geometry):
    # 0.3 / 0.1 у float = 2.9999999999999996; має бути клітинка 3, а не 2
    g = GridGeometry(resolution=0.1, origin_x=0.0, origin_y=0.0, width=10, height=10)
    assert g.world_to_cell(0.3, 0.7) == (3, 7)


def test_negative_coordinates_round_down(geometry):
    # точка лівіше/нижче origin: floor дає -1, а не 0 (як дав би int())
    assert geometry.world_to_cell(-1.05, -2.01) == (-1, -1)


def test_cell_to_world_returns_center(geometry):
    assert geometry.cell_to_world(0, 0) == pytest.approx((-0.95, -1.95))
    assert geometry.cell_to_world(13, 20) == pytest.approx((0.35, 0.05))


@pytest.mark.parametrize('col,row', [(0, 0), (29, 39), (13, 20), (5, 31)])
def test_roundtrip_cell_world_cell(geometry, col, row):
    assert geometry.world_to_cell(*geometry.cell_to_world(col, row)) == (col, row)


def test_roundtrip_error_is_at_most_half_diagonal(geometry):
    x, y = 0.123, 1.987
    cx, cy = geometry.cell_to_world(*geometry.world_to_cell(x, y))
    assert math.hypot(cx - x, cy - y) <= geometry.resolution * math.sqrt(2) / 2


@pytest.mark.parametrize('cell,inside', [
    ((0, 0), True), ((29, 39), True), ((30, 0), False), ((0, 40), False),
    ((-1, 5), False), ((5, -1), False),
])
def test_contains(geometry, cell, inside):
    assert geometry.contains(cell) is inside


def test_world_to_cell_checked_outside_is_none(geometry):
    assert geometry.world_to_cell_checked(100.0, 0.0) is None
    assert geometry.world_to_cell_checked(0.0, 0.0) == (10, 20)


def test_index_is_row_major(geometry):
    assert geometry.index((0, 0)) == 0
    assert geometry.index((29, 0)) == 29
    assert geometry.index((0, 1)) == 30
    assert geometry.index((29, 39)) == 30 * 40 - 1


def test_index_outside_raises(geometry):
    with pytest.raises(IndexError):
        geometry.index((30, 0))


@pytest.mark.parametrize('distance,cells', [(0.0, 0), (0.5, 5), (0.51, 6), (0.05, 1)])
def test_meters_to_cells_rounds_up(geometry, distance, cells):
    assert geometry.meters_to_cells(distance) == cells


def test_meters_to_cells_negative_raises(geometry):
    with pytest.raises(ValueError):
        geometry.meters_to_cells(-0.1)


@pytest.mark.parametrize('resolution', [0.0, -0.05])
def test_invalid_resolution_raises(resolution):
    with pytest.raises(ValueError):
        GridGeometry(resolution=resolution, origin_x=0, origin_y=0, width=1, height=1)


def test_negative_size_raises():
    with pytest.raises(ValueError):
        GridGeometry(resolution=0.1, origin_x=0, origin_y=0, width=-1, height=1)


def test_from_map_info():
    g = GridGeometry.from_map_info(make_info())
    assert g == GridGeometry(0.05, -10.0, -5.0, 400, 200)


def test_from_map_info_rejects_rotated_origin():
    with pytest.raises(ValueError):
        GridGeometry.from_map_info(make_info(yaw=0.3))


def test_from_map_info_accepts_full_turn():
    # кут 2*pi еквівалентний нульовому
    GridGeometry.from_map_info(make_info(yaw=2 * math.pi))
