"""Побудова тестових карт з ASCII: '#' перешкода, '.' вільна, '?' невідома."""
from collections import deque
from types import SimpleNamespace

import numpy as np

from fpv_coursework.mapping.grid import FREE, GridGeometry, OCCUPIED, UNKNOWN
from fpv_coursework.mapping.planning_grid import build_planning_grid

SYMBOLS = {'#': OCCUPIED, '.': FREE, '?': UNKNOWN}


def ascii_grid(text):
    """Рядок i тексту -> рядок (row) i масиву."""
    lines = [line.strip() for line in text.strip().splitlines()]
    return np.array([[SYMBOLS[ch] for ch in line] for line in lines], dtype=np.int16)


def make_planning_grid(text_or_array, resolution=1.0, margin=0.0, unknown_cost=2.0, **kwargs):
    grid = ascii_grid(text_or_array) if isinstance(text_or_array, str) else text_or_array
    height, width = grid.shape
    geometry = GridGeometry(resolution, 0.0, 0.0, width, height)
    return build_planning_grid(grid, geometry, margin, unknown_cost, **kwargs)


def center(cell, resolution=1.0):
    """Центр клітинки (col, row) у світі для карти з origin (0; 0)."""
    return ((cell[0] + 0.5) * resolution, (cell[1] + 0.5) * resolution)


def bfs_steps(traversable, start, goal):
    """Еталон: кількість кроків найкоротшого 4-зв'язного шляху або None."""
    height, width = traversable.shape
    dist = {start: 0}
    queue = deque([start])
    while queue:
        col, row = queue.popleft()
        if (col, row) == goal:
            return dist[goal]
        for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (col + dc, row + dr)
            if 0 <= n[0] < width and 0 <= n[1] < height and traversable[n[1], n[0]] \
                    and n not in dist:
                dist[n] = dist[(col, row)] + 1
                queue.append(n)
    return None


def path_cost(cost, cells):
    """Вартість шляху за правилом A*: сума вартостей клітинок, у які входимо."""
    total = 0.0
    for (c0, r0), (c1, r1) in zip(cells, cells[1:]):
        step = 2 ** 0.5 if c0 != c1 and r0 != r1 else 1.0
        total += step * cost[r1, c1]
    return total


def random_grid(rng, height, width, p_occupied=0.25, p_unknown=0.0):
    p_free = 1.0 - p_occupied - p_unknown
    return rng.choice([FREE, OCCUPIED, UNKNOWN], size=(height, width),
                      p=[p_free, p_occupied, p_unknown]).astype(np.int16)


def search(planner, cost, start, goal):
    """Результат пошуку як об'єкт: cells, expanded_cells, found."""
    cells, expanded = planner.search(cost, start, goal)
    return SimpleNamespace(cells=cells, expanded_cells=expanded, found=cells is not None)
