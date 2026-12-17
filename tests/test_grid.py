"""Карта: формули 5-6, роздування на відступ, розширення, вартості клітинок."""
import numpy as np
import pytest

from conftest import map_msg
from fpv_coursework.grid import build_grid, expand, from_msg, Geometry, inflate, occupied_points

GEO = Geometry(0.1, -1.0, -2.0, 30, 40)


def test_meters_to_cell_and_back():
    assert GEO.to_cell(-1.0, -2.0) == (0, 0)
    assert GEO.to_cell(0.25, 1.37) == (12, 33)
    assert GEO.to_world(12, 33) == pytest.approx((0.25, 1.35))


def test_cell_edges_and_map_bounds():
    assert GEO.to_cell(-0.7, -2.0) == (3, 0)       # 0.3 / 0.1 без EPS дало б клітинку 2
    assert GEO.to_cell(-1.01, -2.01) == (-1, -1)   # floor, а не відкидання дробу
    x, y = GEO.to_world(np.array([0, 29]), np.array([0, 39]))   # і масиви numpy
    assert x == pytest.approx([-0.95, 1.95]) and y == pytest.approx([-1.95, 1.95])


def test_message_is_row_major():
    msg = map_msg(['#..', '...'])
    values, geo = from_msg(msg)
    assert values[1, 0] == 100 and geo.width == 3 and geo.height == 2
    assert occupied_points(msg, 65).tolist() == [[0.5, 1.5]]
    msg.data.pop()
    with pytest.raises(ValueError):
        from_msg(msg)


def test_inflate_disk_and_edges():
    occupied = np.zeros((9, 9), dtype=bool)
    occupied[4, 4] = True
    assert inflate(occupied, 0.1, 0.2).sum() == 13    # клітинки на відстані <= 2
    assert inflate(occupied, 0.1, 0.0).sum() == 1
    corner = np.zeros((5, 5), dtype=bool)
    corner[0, 0] = True
    blocked = inflate(corner, 0.1, 0.1)
    assert blocked.sum() == 3 and not blocked[0, 4] and not blocked[4, 0]  # без «загортання»


def test_expand_keeps_world_coordinates():
    values = np.zeros((2, 2), dtype=np.int16)
    geo = Geometry(1.0, 0.0, 0.0, 2, 2)
    out, new = expand(values, geo, [(-1.5, 0.5)], padding=1.0)
    assert out.shape == (3, 5) and new.to_cell(-1.5, 0.5) == (1, 1)
    assert out[1, 3] == 0 and out[0, 0] == -1     # стара клітинка (0, 0) і нова невідома


def test_build_grid_costs():
    grid = build_grid(*from_msg(map_msg(['#....', '.....', '...??'])), margin=1.0,
                      unknown_cost=3.0, threshold=65, obstacles=[(3.5, 1.5), (99.0, 0.0)])
    assert grid.cost[2, 0] == np.inf and grid.cost[1, 0] == np.inf   # перешкода і відступ
    assert grid.occupied[1, 3] and grid.cost[1, 4] == np.inf         # точка LiDAR
    assert grid.cost[0, 4] == 3.0 and grid.unknown[0, 4]
    assert grid.blocked[0, 3] and not grid.unknown[0, 3]   # невідома в зоні відступу
    assert grid.cost[0, 0] == 1.0
