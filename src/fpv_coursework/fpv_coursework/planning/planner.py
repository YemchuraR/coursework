"""
Планування шляху між двома точками світу за картою.

Перевірки старту й цілі, пошук, згладжування, метрики (таблиця 7 методички).
Не залежить від ROS.
"""
from dataclasses import dataclass, field
import math
import time

import numpy as np

from ..mapping.grid import grid_from_msg
from ..mapping.planning_grid import build_planning_grid
from .smoothing import count_turns, smooth_path


@dataclass
class PlanMetrics:
    planning_time_ms: float = 0.0
    expanded_cells: int = 0
    path_length_m: float = 0.0
    straight_moves: int = 0   # горизонтальні/вертикальні переходи сирого шляху
    diagonal_moves: int = 0
    turns: int = 0
    unknown_cells_on_path: int = 0
    waypoints: int = 0


@dataclass
class PlanResult:
    status: str               # 'ok' або причина відсутності шляху (FR-12)
    message: str
    points: list = field(default_factory=list)
    metrics: PlanMetrics = field(default_factory=PlanMetrics)

    @property
    def ok(self):
        return self.status == 'ok'


@dataclass(frozen=True)
class PlanningConfig:
    safety_margin: float = 0.5
    unknown_cost: float = 3.0
    occupied_threshold: int = 65
    smoothing: str = 'until_stable'
    map_padding: float = 1.0


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def plan_on_grid(planner, grid, start, goal, smoothing='until_stable'):
    """Шлях start -> goal на готовій сітці; точки: точні start, goal і центри вершин."""
    geo = grid.geometry
    s, g = geo.world_to_cell(*start), geo.world_to_cell(*goal)
    if not (geo.contains(s) and geo.contains(g)):
        return PlanResult('no_path', 'start or goal is outside the map')
    if grid.occupied[s[1], s[0]]:
        return PlanResult('start_in_obstacle', f'start {_fmt(start)} is inside an obstacle')
    if grid.occupied[g[1], g[0]]:
        return PlanResult('goal_in_obstacle', f'goal {_fmt(goal)} is inside an obstacle')
    if grid.blocked[g[1], g[0]]:
        return PlanResult('goal_in_safety_margin',
                          f'goal {_fmt(goal)} is closer to an obstacle than the safety margin')

    # Старт у зоні відступу: спершу вихід до найближчої вільної клітинки
    traversable = ~grid.blocked
    prefix = []
    if grid.blocked[s[1], s[0]]:
        # Найглибша точка зони - на відстані margin * sqrt(2) кроками по осях
        escape = grid.escape_path(s, geo.meters_to_cells(grid.margin * math.sqrt(2.0)) + 2)
        if escape is None:
            return PlanResult('start_trapped', f'no free cell reachable from {_fmt(start)}')
        prefix, s = escape[:-1], escape[-1]
        for col, row in prefix:
            traversable[row, col] = True

    cells, expanded = planner.search(grid.cost, s, g)
    if cells is None:
        return PlanResult('no_path', f'no path {_fmt(start)} -> {_fmt(goal)} with {planner.name}',
                          metrics=PlanMetrics(expanded_cells=expanded))
    cells = prefix + cells
    vertices = smooth_path(cells, traversable, smoothing, grid.unknown)
    points = [start] + [geo.cell_to_world(*c) for c in vertices[1:-1]] + [goal]
    diagonal = sum(1 for a, b in zip(cells, cells[1:]) if a[0] != b[0] and a[1] != b[1])
    metrics = PlanMetrics(
        expanded_cells=expanded, path_length_m=path_length(points),
        straight_moves=len(cells) - 1 - diagonal, diagonal_moves=diagonal,
        turns=count_turns(vertices), waypoints=len(points),
        unknown_cells_on_path=sum(1 for c, r in cells if grid.unknown[r, c]))
    return PlanResult('ok', f'path found with {planner.name}', points, metrics)


class MapPlanner:
    """Карта (OccupancyGrid) + алгоритм + налаштування -> шлях і метрики."""

    def __init__(self, planner, config):
        self.planner = planner
        self.config = config

    def plan(self, map_msg, start, goal, obstacle_points=()):
        """Час планування включає побудову сітки з карти (розділ 10 методички)."""
        t0 = time.perf_counter()
        cfg = self.config
        values, geometry = grid_from_msg(map_msg)
        grid = build_planning_grid(values, geometry, cfg.safety_margin, cfg.unknown_cost,
                                   cfg.occupied_threshold, [start, goal], cfg.map_padding,
                                   obstacle_points)
        result = plan_on_grid(self.planner, grid, start, goal, cfg.smoothing)
        result.metrics.planning_time_ms = (time.perf_counter() - t0) * 1000.0
        return result

    def occupied_points(self, map_msg):
        """Центри зайнятих клітинок карти, масив (N, 2)."""
        values, geo = grid_from_msg(map_msg)
        rows, cols = np.nonzero(values >= self.config.occupied_threshold)
        return np.column_stack((geo.origin_x + (cols + 0.5) * geo.resolution,
                                geo.origin_y + (rows + 0.5) * geo.resolution))


def _fmt(point):
    return f'({point[0]:.2f}; {point[1]:.2f})'
