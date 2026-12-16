"""
Сітка для планування (розділи 8.1-8.2 методички).

- зайняті клітинки, роздуті на безпечний відступ, непрохідні (вартість inf);
- невідомі клітинки прохідні з підвищеною вартістю unknown_cost;
- вільні клітинки мають вартість 1.
"""
from dataclasses import dataclass

import numpy as np

from .grid import GridGeometry, OCCUPIED, UNKNOWN


@dataclass
class PlanningGrid:
    geometry: GridGeometry
    cost: np.ndarray       # вартість входу в клітинку [row, col]
    occupied: np.ndarray   # перешкоди
    blocked: np.ndarray    # перешкоди + зона відступу
    unknown: np.ndarray    # невідомі (поза зоною відступу)
    margin: float          # безпечний відступ, м

    def escape_path(self, start, max_steps):
        """
        Найкоротший вихід (BFS, 4 сусіди) із зони відступу до вільної клітинки.

        Потрібен, коли дрон опинився ближче до перешкоди, ніж відступ
        (наприклад, після зупинки перед новою перешкодою).
        """
        parents = {start: None}
        frontier = [start]
        for _ in range(max_steps + 1):
            free = [c for c in frontier if not self.blocked[c[1], c[0]]]
            if free:
                cell = min(free, key=lambda c: (c[0] - start[0]) ** 2 + (c[1] - start[1]) ** 2)
                path = [cell]
                while parents[path[-1]] is not None:
                    path.append(parents[path[-1]])
                return path[::-1]
            next_frontier = []
            for col, row in frontier:
                for n in ((col + 1, row), (col - 1, row), (col, row + 1), (col, row - 1)):
                    if (n not in parents and self.geometry.contains(n)
                            and not self.occupied[n[1], n[0]]):
                        parents[n] = (col, row)
                        next_frontier.append(n)
            frontier = next_frontier
        return None


def inflate(occupied, resolution, margin):
    """Маска клітинок, центр яких не далі margin від центру зайнятої клітинки."""
    blocked = occupied.copy()
    height, width = occupied.shape
    reach = int(margin / resolution + 1e-9)
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            if (dr * dr + dc * dc) * resolution ** 2 > margin ** 2 + 1e-9:
                continue
            if abs(dr) >= height or abs(dc) >= width:
                continue
            # blocked[r + dr, c + dc] |= occupied[r, c] без «загортання» країв
            blocked[max(dr, 0):height + min(dr, 0), max(dc, 0):width + min(dc, 0)] |= \
                occupied[max(-dr, 0):height - max(dr, 0), max(-dc, 0):width - max(dc, 0)]
    return blocked


def expand_to_include(values, geometry, points, padding):
    """Розширює карту невідомими клітинками, щоб старт і цілі були в ній з запасом."""
    pad = geometry.meters_to_cells(padding)
    cells = [geometry.world_to_cell(x, y) for x, y in points]
    min_col = min([0] + [c - pad for c, _ in cells])
    min_row = min([0] + [r - pad for _, r in cells])
    max_col = max([geometry.width - 1] + [c + pad for c, _ in cells])
    max_row = max([geometry.height - 1] + [r + pad for _, r in cells])
    width, height = max_col - min_col + 1, max_row - min_row + 1
    if (width, height) == (geometry.width, geometry.height):
        return values, geometry
    expanded = np.full((height, width), UNKNOWN, dtype=values.dtype)
    expanded[-min_row:-min_row + geometry.height, -min_col:-min_col + geometry.width] = values
    res = geometry.resolution
    return expanded, GridGeometry(res, geometry.origin_x + min_col * res,
                                  geometry.origin_y + min_row * res, width, height)


def build_planning_grid(values, geometry, safety_margin, unknown_cost, occupied_threshold=65,
                        include_points=(), padding=1.0, obstacle_points=()):
    """
    Сітка планування з карти values [row, col].

    obstacle_points - точки поточного скану LiDAR (світові координати): перешкоди,
    яких ще немає на карті SLAM, теж стають зайнятими.
    """
    values, geometry = expand_to_include(np.asarray(values), geometry, include_points, padding)
    values = values.copy()
    for x, y in obstacle_points:
        col, row = geometry.world_to_cell(x, y)
        if geometry.contains((col, row)):
            values[row, col] = OCCUPIED
    occupied = values >= occupied_threshold
    blocked = inflate(occupied, geometry.resolution, safety_margin)
    unknown = (values == UNKNOWN) & ~blocked
    cost = np.ones(values.shape)
    cost[unknown] = unknown_cost
    cost[blocked] = np.inf
    return PlanningGrid(geometry, cost, occupied, blocked, unknown, safety_margin)
