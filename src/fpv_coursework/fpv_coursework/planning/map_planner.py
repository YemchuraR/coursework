"""
Планування за повідомленням карти (nav_msgs/OccupancyGrid або схожим об'єктом).

Спільне для вузла попереднього перегляду маршруту і вузла місії (NFR-10).
Не імпортує ROS: використовує лише поля info.* і data повідомлення.
"""
from dataclasses import dataclass
import time
from typing import Iterable, Tuple

import numpy as np

from ..mapping.grid import GridGeometry
from ..mapping.inflation import grid_from_data
from ..mapping.planning_grid import build_planning_grid, PlanningGrid
from .base import GridPlanner, PlanResult
from .service import plan_path

Point = Tuple[float, float]


@dataclass(frozen=True)
class MapPlanningConfig:
    safety_margin: float = 0.5
    unknown_cost: float = 3.0
    occupied_threshold: int = 65
    smoothing: str = 'until_stable'
    map_padding: float = 1.0


class MapPathPlanner:
    """Карта + алгоритм + налаштування -> шлях між точками світу."""

    def __init__(self, planner: GridPlanner, config: MapPlanningConfig):
        self.planner = planner
        self.config = config

    def build_grid(self, map_msg, include_points: Iterable[Point],
                   obstacle_points: Iterable[Point] = ()) -> PlanningGrid:
        info = map_msg.info
        geometry = GridGeometry.from_map_info(info)
        values = grid_from_data(map_msg.data, info.width, info.height)
        cfg = self.config
        return build_planning_grid(values, geometry, cfg.safety_margin, cfg.unknown_cost,
                                   cfg.occupied_threshold, include_points=include_points,
                                   padding=cfg.map_padding, obstacle_points=obstacle_points)

    def plan(self, grid: PlanningGrid, start: Point, goal: Point,
             grid_time_ms: float = 0.0) -> PlanResult:
        """Шлях на готовій сітці; grid_time_ms додається до часу планування."""
        result = plan_path(self.planner, grid, start, goal, self.config.smoothing)
        result.metrics.planning_time_ms += grid_time_ms
        return result

    def plan_on_map(self, map_msg, start: Point, goal: Point,
                    obstacle_points: Iterable[Point] = ()) -> PlanResult:
        """Повний цикл: сітка з карти (+ точки LiDAR) + пошук; час включає обидва."""
        t0 = time.perf_counter()
        grid = self.build_grid(map_msg, [start, goal], obstacle_points)
        return self.plan(grid, start, goal, (time.perf_counter() - t0) * 1000.0)

    def occupied_points(self, map_msg) -> np.ndarray:
        """Центри зайнятих клітинок карти, (N, 2) у світових координатах."""
        info = map_msg.info
        geometry = GridGeometry.from_map_info(info)
        values = grid_from_data(map_msg.data, info.width, info.height)
        rows, cols = np.nonzero(values >= self.config.occupied_threshold)
        res = geometry.resolution
        return np.column_stack((geometry.origin_x + (cols + 0.5) * res,
                                geometry.origin_y + (rows + 0.5) * res))
