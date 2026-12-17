"""Карта: метри <-> клітинки (формули 5-6), сітка вартостей з безпечним відступом (8.1)."""
from collections import namedtuple
from dataclasses import dataclass
import math

import numpy as np

UNKNOWN, OCCUPIED = -1, 100
EPS = 1e-9  # 0.3 / 0.1 = 2.9999999999999996: без допуску floor дасть сусідню клітинку


@dataclass(frozen=True)
class Geometry:
    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int

    def to_cell(self, x, y):
        return (math.floor((x - self.origin_x) / self.resolution + EPS),
                math.floor((y - self.origin_y) / self.resolution + EPS))

    def to_world(self, col, row):   # центр клітинки; працює і з масивами numpy
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)


# Масиви [row, col]: вартість входу, перешкоди, перешкоди + відступ, невідомі поза відступом
Grid = namedtuple('Grid', 'geometry cost occupied blocked unknown')


def from_msg(map_msg):
    """Карта OccupancyGrid -> (значення [row, col], геометрія); data[row * width + col]."""
    info = map_msg.info
    values = np.asarray(map_msg.data, dtype=np.int16).reshape(info.height, info.width)
    return values, Geometry(float(info.resolution), float(info.origin.position.x),
                            float(info.origin.position.y), int(info.width), int(info.height))


def occupied_points(map_msg, threshold):
    values, geo = from_msg(map_msg)
    rows, cols = np.nonzero(values >= threshold)
    return np.column_stack(geo.to_world(cols, rows))


def inflate(occupied, resolution, margin):
    """Клітинки, центр яких не далі margin від центру зайнятої клітинки."""
    height, width = occupied.shape
    reach = int(margin / resolution + EPS)
    padded = np.pad(occupied, reach)   # зсуви без «загортання» країв
    blocked = occupied.copy()
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            if (dr * dr + dc * dc) * resolution ** 2 <= margin ** 2 + EPS:
                blocked |= padded[reach + dr:reach + dr + height, reach + dc:reach + dc + width]
    return blocked


def expand(values, geo, points, padding):
    """Дописує невідомі клітинки, щоб усі точки були на карті з запасом padding, м."""
    pad = math.ceil(padding / geo.resolution - EPS)
    cells = [geo.to_cell(x, y) for x, y in points]
    col0 = min([0] + [c - pad for c, _ in cells])
    row0 = min([0] + [r - pad for _, r in cells])
    width = max([geo.width - 1] + [c + pad for c, _ in cells]) - col0 + 1
    height = max([geo.height - 1] + [r + pad for _, r in cells]) - row0 + 1
    out = np.full((height, width), UNKNOWN, dtype=values.dtype)
    out[-row0:-row0 + geo.height, -col0:-col0 + geo.width] = values
    res = geo.resolution
    return out, Geometry(res, geo.origin_x + col0 * res, geo.origin_y + row0 * res, width, height)


def build_grid(values, geo, margin, unknown_cost, threshold, points=(), padding=1.0,
               obstacles=()):
    """Сітка планування; obstacles - точки скану LiDAR, яких ще немає на карті SLAM."""
    values, geo = expand(np.asarray(values), geo, points, padding)
    for col, row in (geo.to_cell(x, y) for x, y in obstacles):
        if 0 <= col < geo.width and 0 <= row < geo.height:
            values[row, col] = OCCUPIED
    occupied = values >= threshold
    blocked = inflate(occupied, geo.resolution, margin)
    unknown = (values == UNKNOWN) & ~blocked
    cost = np.ones(values.shape)
    cost[unknown] = unknown_cost
    cost[blocked] = np.inf
    return Grid(geo, cost, occupied, blocked, unknown)
