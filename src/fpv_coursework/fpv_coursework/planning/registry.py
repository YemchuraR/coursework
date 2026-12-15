"""
Створення планувальника за назвою з конфігурації (NFR-8, NFR-9).

Новий алгоритм: клас-нащадок GridPlanner + рядок у PLANNERS. Решта системи
працює з ним через create_planner без змін.
"""
from typing import Callable, Dict

from .astar import AStarPlanner
from .base import GridPlanner


def _astar(neighbors: int = 4, heuristic: str = 'manhattan',
           heuristic_weight: float = 1.0) -> GridPlanner:
    return AStarPlanner(neighbors, heuristic, heuristic_weight)


def _dijkstra(neighbors: int = 8, **_ignored) -> GridPlanner:
    return AStarPlanner(neighbors, 'zero', 0.0)


PLANNERS: Dict[str, Callable[..., GridPlanner]] = {
    'astar': _astar,
    'dijkstra': _dijkstra,
}


def create_planner(algorithm: str, **params) -> GridPlanner:
    """Планувальник за назвою алгоритму і його параметрами."""
    try:
        factory = PLANNERS[algorithm]
    except KeyError:
        raise ValueError(
            f'unknown planning algorithm {algorithm!r}, expected one of {sorted(PLANNERS)}'
        ) from None
    return factory(**params)
