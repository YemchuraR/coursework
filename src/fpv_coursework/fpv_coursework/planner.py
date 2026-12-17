"""Шлях між двома точками за картою: сітка, A*, згладжування, метрики таблиці 7."""
from dataclasses import dataclass
import math
import time

import numpy as np

from .astar import astar
from .grid import build_grid, from_msg
from .smoothing import count_turns, MODES, smooth_path

ESCAPE_COST = 100.0   # клітинка зони відступу біля старту


@dataclass
class Metrics:
    planning_time_ms: float = 0.0
    expanded_cells: int = 0
    path_length_m: float = 0.0
    straight_moves: int = 0     # переходи по горизонталі/вертикалі у шляху A*
    diagonal_moves: int = 0     # з 4 сусідами завжди 0 (показник таблиці 7)
    turns: int = 0              # після згладжування
    unknown_cells_on_path: int = 0


def check_planner(cfg):
    """Параметри планувальника при старті (FR-5, NFR-2, NFR-8); назва алгоритму для журналу."""
    if cfg.neighbors != 4 or cfg.heuristic != 'manhattan':
        raise ValueError(f'planner supports neighbors: 4 and heuristic: manhattan (variant 31), '
                         f'got neighbors: {cfg.neighbors}, heuristic: {cfg.heuristic}')
    if cfg.heuristic_weight < 0:
        raise ValueError(f'planner.heuristic_weight must be >= 0, got {cfg.heuristic_weight}')
    if cfg.smoothing not in MODES:
        raise ValueError(f'smoothing must be one of {MODES}, got {cfg.smoothing!r}')
    w = cfg.heuristic_weight
    return 'Dijkstra' if w == 0 else f'A* (w={w:g})' if w == 1 else f'Weighted A* (w={w:g})'


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def fmt(point):
    return f'({point[0]:.2f}; {point[1]:.2f})'


def plan(map_msg, start, goal, cfg, obstacles=()):
    """(точки шляху або None, метрики, причина відсутності шляху); час - разом із сіткою."""
    started = time.perf_counter()
    metrics = Metrics()
    values, geo = from_msg(map_msg)
    grid = build_grid(values, geo, cfg.safety_margin, cfg.unknown_cost, cfg.occupied_threshold,
                      (start, goal), cfg.map_padding, obstacles)
    points, error = search(grid, start, goal, cfg, metrics)
    metrics.planning_time_ms = (time.perf_counter() - started) * 1000.0
    return points, metrics, error


def search(grid, start, goal, cfg, metrics):
    """Перевірки старту і цілі, A*, згладжування; точки - точні start, goal і центри вершин."""
    geo = grid.geometry
    s, g = geo.to_cell(*start), geo.to_cell(*goal)
    if grid.occupied[s[1], s[0]]:
        return None, f'start {fmt(start)} is inside an obstacle'
    if grid.blocked[g[1], g[0]]:
        return None, f'goal {fmt(goal)} is inside an obstacle or its safety margin'
    cost = grid.cost
    if grid.blocked[s[1], s[0]]:
        # Старт у зоні відступу (зупинка біля перешкоди): клітинки зони поруч прохідні,
        # але дорогі - A* спершу виходить із зони найкоротшим шляхом
        rows, cols = np.indices(cost.shape)
        radius = 2 * cfg.safety_margin / geo.resolution
        near = (cols - s[0]) ** 2 + (rows - s[1]) ** 2 <= radius ** 2
        cost = np.where(near & grid.blocked & ~grid.occupied, ESCAPE_COST, cost)
    cells, metrics.expanded_cells = astar(cost, s, g, cfg.heuristic_weight)
    if cells is None:
        return None, f'no path {fmt(start)} -> {fmt(goal)}'
    free = ~grid.blocked
    for col, row in cells:     # вихід із зони відступу теж дозволений для згладжування
        free[row, col] = True
    vertices = smooth_path(cells, free, grid.unknown, cfg.smoothing)
    points = [start] + [geo.to_world(*c) for c in vertices[1:-1]] + [goal]
    metrics.path_length_m = path_length(points)
    metrics.straight_moves = len(cells) - 1
    metrics.turns = count_turns(vertices)
    metrics.unknown_cells_on_path = sum(1 for c, r in cells if grid.unknown[r, c])
    return points, None
