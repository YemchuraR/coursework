"""Карта: формули 5-6, роздування на відступ, вартості клітинок."""
import numpy as np
import pytest

from conftest import map_msg
from fpv_coursework.grid import build_grid, from_msg, Geometry, inflate, occupied_points

GEO = Geometry(0.1, -1.0, -2.0, 30, 40)


def test_cells_and_inflation():
    assert GEO.to_cell(0.25, 1.37) == (12, 33)
    assert GEO.to_world(12, 33) == pytest.approx((0.25, 1.35))
    assert GEO.to_cell(-0.7, -2.0) == (3, 0)       # 0.3 / 0.1 без EPS дало б клітинку 2
    assert GEO.to_cell(-1.01, -2.01) == (-1, -1)   # floor, а не відкидання дробу
    occupied = np.zeros((9, 9), dtype=bool)
    occupied[0, 0] = occupied[4, 4] = True
    assert inflate(occupied, 0.1, 0.2).sum() == 13 + 6   # диск і обрізаний край без «загортання»


def test_grid_costs_and_wrong_message():
    msg = map_msg(['#....', '.....', '...??'])
    assert occupied_points(msg, 65).tolist() == [[0.5, 2.5]]
    grid = build_grid(*from_msg(msg), margin=1.0, unknown_cost=3.0, threshold=65,
                      obstacles=[(3.5, 1.5)])
    assert grid.cost[2, 0] == np.inf and grid.cost[1, 0] == np.inf   # перешкода і відступ
    assert grid.occupied[1, 3] and grid.cost[0, 4] == 3.0 and grid.cost[0, 0] == 1.0
    msg.data.pop()
    with pytest.raises(ValueError):
        from_msg(msg)
