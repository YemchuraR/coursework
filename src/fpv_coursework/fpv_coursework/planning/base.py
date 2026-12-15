"""
Спільний інтерфейс планувальника на сітці (NFR-8).

Планувальник отримує лише масив вартостей і клітинки старту та цілі, тому
алгоритм можна замінити, не змінюючи побудову карти, згладжування, керування
місією і виконання шляху. Новий алгоритм реєструється в planning.registry.
"""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional, Tuple

import numpy as np

Cell = Tuple[int, int]  # (col, row), як у mapping.grid


@dataclass
class SearchResult:
    """Результат пошуку на сітці: клітинки від старту до цілі або None."""

    cells: Optional[List[Cell]]
    expanded_cells: int

    @property
    def found(self) -> bool:
        return self.cells is not None


class GridPlanner(ABC):
    """Алгоритм пошуку шляху на сітці вартостей."""

    #: Назва для журналів і результатів експериментів
    name = 'planner'

    @abstractmethod
    def search(self, cost: np.ndarray, start: Cell, goal: Cell) -> SearchResult:
        """
        Шукає шлях мінімальної вартості.

        cost[row, col] - вартість входу в клітинку (>= 1), inf - непрохідна.
        Старт і ціль мають бути в межах сітки; їхню прохідність перевіряє
        викликач (planning.service), тут вона не гарантується.
        """


class PlanStatus(Enum):
    """Результат планування; усе, крім OK, означає відсутність шляху (FR-12)."""

    OK = 'ok'
    START_IN_OBSTACLE = 'start_in_obstacle'
    START_TRAPPED = 'start_trapped'
    GOAL_IN_OBSTACLE = 'goal_in_obstacle'
    GOAL_IN_SAFETY_MARGIN = 'goal_in_safety_margin'
    NO_PATH = 'no_path'


@dataclass
class PlanMetrics:
    """Показники з таблиці 7 методичних вказівок, що стосуються планування."""

    planning_time_ms: float = 0.0
    expanded_cells: int = 0
    raw_path_length_m: float = 0.0
    path_length_m: float = 0.0
    straight_moves: int = 0
    diagonal_moves: int = 0
    turns: int = 0
    unknown_cells_on_path: int = 0
    raw_waypoints: int = 0
    waypoints: int = 0


@dataclass
class PlanResult:
    """Шлях у координатах світу (після згладжування) і метрики."""

    status: PlanStatus
    message: str
    points: List[Tuple[float, float]] = field(default_factory=list)
    raw_cells: List[Cell] = field(default_factory=list)
    cells: List[Cell] = field(default_factory=list)
    metrics: PlanMetrics = field(default_factory=PlanMetrics)

    @property
    def ok(self) -> bool:
        return self.status is PlanStatus.OK
