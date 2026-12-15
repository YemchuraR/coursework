"""
Сітка для планування: карта зайнятості -> вартість проходу клітинок.

Правила (розділи 8.1-8.2 методичних вказівок):
- зайняті клітинки, роздуті на безпечний відступ, непрохідні;
- невідомі клітинки прохідні з підвищеною вартістю unknown_cost;
- вільні клітинки мають вартість 1.

Карту можна розширити невідомими клітинками, щоб у неї потрапили старт і
ціль, яких SLAM ще не бачив (інакше точку поза картою неможливо спланувати).
"""
from dataclasses import dataclass
import math
from typing import Iterable, List, Optional, Tuple

import numpy as np

from .grid import Cell, GridGeometry, Point
from .inflation import (
    DEFAULT_OCCUPIED_THRESHOLD, inflate_obstacles, OCCUPIED, occupied_mask, UNKNOWN,
)

FREE_COST = 1.0


@dataclass
class PlanningGrid:
    """Вартість входу в кожну клітинку [row, col]; inf - непрохідна."""

    geometry: GridGeometry
    cost: np.ndarray
    occupied: np.ndarray
    blocked: np.ndarray
    unknown: np.ndarray
    safety_margin: float

    def cell_cost(self, cell: Cell) -> float:
        col, row = cell
        return float(self.cost[row, col])

    def is_blocked(self, cell: Cell) -> bool:
        col, row = cell
        return bool(self.blocked[row, col])

    def is_occupied(self, cell: Cell) -> bool:
        col, row = cell
        return bool(self.occupied[row, col])

    def is_unknown(self, cell: Cell) -> bool:
        col, row = cell
        return bool(self.unknown[row, col])

    def escape_path(self, start: Cell, max_steps: int) -> Optional[List[Cell]]:
        """
        Найкоротший вихід із зони безпечного відступу до незаблокованої клітинки.

        Пошук у ширину (4 сусіди) лише по незайнятих клітинках, не більше
        max_steps кроків. Повертає клітинки від start до вільної включно
        ([start], якщо start уже вільна) або None. Потрібен, коли дрон
        опинився ближче до перешкоди, ніж безпечний відступ.
        """
        if not self.geometry.contains(start) or self.is_occupied(start):
            return None
        parents = {start: None}
        frontier = [start]
        for _ in range(max_steps + 1):
            free = [cell for cell in frontier if not self.is_blocked(cell)]
            if free:
                # серед рівновіддалених за кроками - найближча по прямій
                target = min(free, key=lambda c: (c[0] - start[0]) ** 2 + (c[1] - start[1]) ** 2)
                path = [target]
                while parents[path[-1]] is not None:
                    path.append(parents[path[-1]])
                return path[::-1]
            next_frontier = []
            for cell in frontier:
                col, row = cell
                for neighbor in ((col + 1, row), (col - 1, row), (col, row + 1), (col, row - 1)):
                    if (neighbor not in parents and self.geometry.contains(neighbor)
                            and not self.is_occupied(neighbor)):
                        parents[neighbor] = cell
                        next_frontier.append(neighbor)
            frontier = next_frontier
        return None


def expand_to_include(grid: np.ndarray,
                      geometry: GridGeometry,
                      points: Iterable[Point],
                      padding: float) -> Tuple[np.ndarray, GridGeometry]:
    """
    Розширює карту невідомими клітинками, щоб усі точки були в ній з запасом.

    Нові межі вирівняні по сітці вихідної карти, тому координати існуючих
    клітинок у світі не змінюються.
    """
    if padding < 0.0:
        raise ValueError(f'padding must be >= 0, got {padding}')
    res = geometry.resolution
    pad_cells = geometry.meters_to_cells(padding)
    min_col, min_row = 0, 0
    max_col, max_row = geometry.width - 1, geometry.height - 1
    for x, y in points:
        col, row = geometry.world_to_cell(x, y)
        min_col = min(min_col, col - pad_cells)
        min_row = min(min_row, row - pad_cells)
        max_col = max(max_col, col + pad_cells)
        max_row = max(max_row, row + pad_cells)

    if (min_col, min_row) == (0, 0) and (max_col, max_row) == (
            geometry.width - 1, geometry.height - 1):
        return grid, geometry

    width = max_col - min_col + 1
    height = max_row - min_row + 1
    expanded = np.full((height, width), UNKNOWN, dtype=np.asarray(grid).dtype)
    expanded[-min_row:-min_row + geometry.height, -min_col:-min_col + geometry.width] = grid
    new_geometry = GridGeometry(
        resolution=res,
        origin_x=geometry.origin_x + min_col * res,
        origin_y=geometry.origin_y + min_row * res,
        width=width,
        height=height,
    )
    return expanded, new_geometry


def build_planning_grid(grid: np.ndarray,
                        geometry: GridGeometry,
                        safety_margin: float,
                        unknown_cost: float,
                        occupied_threshold: int = DEFAULT_OCCUPIED_THRESHOLD,
                        include_points: Iterable[Point] = (),
                        padding: float = 1.0,
                        obstacle_points: Iterable[Point] = ()) -> PlanningGrid:
    """
    Будує PlanningGrid з масиву значень OccupancyGrid [row, col].

    obstacle_points - додаткові перешкоди у світових координатах (наприклад,
    точки поточного скану LiDAR, яких ще немає на карті SLAM): клітинки з ними
    вважаються зайнятими; точки поза картою ігноруються.
    """
    if not unknown_cost >= FREE_COST:
        # Менша вартість зробила б манхеттенську евристику недопустимою
        raise ValueError(f'unknown_cost must be >= {FREE_COST}, got {unknown_cost}')
    if not math.isfinite(unknown_cost):
        raise ValueError('unknown_cost must be finite (unknown cells are passable)')

    points = list(include_points)
    if points:
        grid, geometry = expand_to_include(grid, geometry, points, padding)
    grid = np.asarray(grid)
    obstacle_cells = [geometry.world_to_cell(x, y) for x, y in obstacle_points]
    obstacle_cells = [c for c in obstacle_cells if geometry.contains(c)]
    if obstacle_cells:
        grid = grid.copy()
        cols, rows = zip(*obstacle_cells)
        grid[list(rows), list(cols)] = OCCUPIED

    occupied = occupied_mask(grid, occupied_threshold)
    blocked = inflate_obstacles(grid, geometry.resolution, safety_margin, occupied_threshold)
    unknown = (grid == UNKNOWN) & ~blocked

    cost = np.full(grid.shape, FREE_COST)
    cost[unknown] = unknown_cost
    cost[blocked] = math.inf
    return PlanningGrid(geometry, cost, occupied, blocked, unknown, safety_margin)
