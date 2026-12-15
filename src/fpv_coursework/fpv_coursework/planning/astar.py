"""
A* на сітці з налаштовуваними сусідством, евристикою і вагою.

Варіанти з додатка В методичних вказівок:
    A: neighbors=4, heuristic='manhattan', weight=1.0   (варіант 31)
    B: neighbors=8, heuristic='diagonal',  weight=1.0
    C: neighbors=8, heuristic='diagonal',  weight=1.5   (Weighted A*)
    D: neighbors=8, heuristic='zero',      weight=0     (Dijkstra)

Вартість кроку = довжина кроку (1 або sqrt(2)) x вартість клітинки, в яку
входимо (planning_grid: 1 - вільна, unknown_cost - невідома). Діагональний
крок крізь кут перешкоди заборонено (обидві суміжні клітинки мають бути
прохідні).
"""
import heapq
import itertools
import math
from typing import Callable, Dict

import numpy as np

from .base import Cell, GridPlanner, SearchResult

SQRT2 = math.sqrt(2.0)

NEIGHBORS_4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
NEIGHBORS_8 = NEIGHBORS_4 + ((1, 1), (1, -1), (-1, 1), (-1, -1))


def manhattan(dc: int, dr: int) -> float:
    return float(abs(dc) + abs(dr))


def diagonal(dc: int, dr: int) -> float:
    """Октильна відстань: точна для 8-сусідства з діагоналлю sqrt(2)."""
    dc, dr = abs(dc), abs(dr)
    return float(max(dc, dr) + (SQRT2 - 1.0) * min(dc, dr))


def euclidean(dc: int, dr: int) -> float:
    return math.hypot(dc, dr)


def zero(dc: int, dr: int) -> float:
    return 0.0


HEURISTICS: Dict[str, Callable[[int, int], float]] = {
    'manhattan': manhattan,
    'diagonal': diagonal,
    'euclidean': euclidean,
    'zero': zero,
}


class AStarPlanner(GridPlanner):
    """A* / Weighted A* / Dijkstra залежно від параметрів."""

    def __init__(self, neighbors: int = 4, heuristic: str = 'manhattan',
                 heuristic_weight: float = 1.0):
        if neighbors not in (4, 8):
            raise ValueError(f'neighbors must be 4 or 8, got {neighbors}')
        if heuristic not in HEURISTICS:
            raise ValueError(
                f'unknown heuristic {heuristic!r}, expected one of {sorted(HEURISTICS)}')
        if heuristic_weight < 0.0:
            raise ValueError(f'heuristic_weight must be >= 0, got {heuristic_weight}')
        if neighbors == 8 and heuristic == 'manhattan' and heuristic_weight > 0:
            # Манхеттенська переоцінює діагональні шляхи -> шлях не оптимальний
            raise ValueError('manhattan heuristic is not admissible for 8 neighbors')
        self.neighbors = neighbors
        self.heuristic_name = heuristic
        self.heuristic = HEURISTICS[heuristic]
        self.weight = float(heuristic_weight)
        self._moves = NEIGHBORS_4 if neighbors == 4 else NEIGHBORS_8
        self.name = (f'A*(n={neighbors}, h={heuristic}, w={self.weight:g})'
                     if self.weight > 0 else f'Dijkstra(n={neighbors})')

    def search(self, cost: np.ndarray, start: Cell, goal: Cell) -> SearchResult:
        height, width = cost.shape
        goal_col, goal_row = goal

        def h(cell: Cell) -> float:
            if self.weight == 0.0:
                return 0.0
            return self.weight * self.heuristic(goal_col - cell[0], goal_row - cell[1])

        # Черга: (f, h, порядковий номер, клітинка). Менша h при рівній f -
        # глибші вузли першими (менше розгорнутих клітинок); номер робить
        # порядок детермінованим.
        counter = itertools.count()
        g_score = {start: 0.0}
        came_from = {}
        closed = set()
        start_h = h(start)
        queue = [(start_h, start_h, next(counter), start)]
        expanded = 0

        while queue:
            _, _, _, current = heapq.heappop(queue)
            if current in closed:
                continue
            closed.add(current)
            expanded += 1
            if current == goal:
                return SearchResult(self._reconstruct(came_from, current), expanded)

            col, row = current
            base_g = g_score[current]
            for dc, dr in self._moves:
                ncol, nrow = col + dc, row + dr
                if not (0 <= ncol < width and 0 <= nrow < height):
                    continue
                enter_cost = cost[nrow, ncol]
                if not math.isfinite(enter_cost):
                    continue
                if dc and dr:
                    # Заборона проходу крізь кут перешкоди
                    if not (math.isfinite(cost[row, ncol]) and math.isfinite(cost[nrow, col])):
                        continue
                    step = SQRT2 * enter_cost
                else:
                    step = float(enter_cost)
                neighbor = (ncol, nrow)
                tentative = base_g + step
                if tentative < g_score.get(neighbor, math.inf):
                    g_score[neighbor] = tentative
                    came_from[neighbor] = current
                    nh = h(neighbor)
                    heapq.heappush(queue, (tentative + nh, nh, next(counter), neighbor))

        return SearchResult(None, expanded)

    @staticmethod
    def _reconstruct(came_from, current):
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path
