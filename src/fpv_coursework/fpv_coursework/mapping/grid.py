"""
Геометрія карти зайнятості: метри <-> клітинки (формули 5-6 методички).

    col = floor((x - origin_x) / resolution),  row = floor((y - origin_y) / resolution)

У nav_msgs/OccupancyGrid.data клітинка (col, row) має індекс row * width + col.
Значення: 0..100 - імовірність зайнятості, -1 - невідома.
"""
from dataclasses import dataclass
import math

import numpy as np

FREE, OCCUPIED, UNKNOWN = 0, 100, -1
EDGE_EPS = 1e-9  # 0.3 / 0.1 = 2.9999999999999996: без допуску floor дасть сусідню клітинку


@dataclass(frozen=True)
class GridGeometry:
    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int

    @classmethod
    def from_map_info(cls, info):
        """Геометрія з nav_msgs/MapMetaData (slam_toolbox публікує карту без повороту)."""
        return cls(float(info.resolution), float(info.origin.position.x),
                   float(info.origin.position.y), int(info.width), int(info.height))

    def world_to_cell(self, x, y):
        col = math.floor((x - self.origin_x) / self.resolution + EDGE_EPS)
        row = math.floor((y - self.origin_y) / self.resolution + EDGE_EPS)
        return col, row

    def cell_to_world(self, col, row):
        """Центр клітинки, м."""
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def contains(self, cell):
        col, row = cell
        return 0 <= col < self.width and 0 <= row < self.height

    def meters_to_cells(self, distance):
        return math.ceil(distance / self.resolution - EDGE_EPS)


def grid_from_msg(map_msg):
    """Повідомлення OccupancyGrid -> (масив [row, col], геометрія)."""
    info = map_msg.info
    values = np.asarray(map_msg.data, dtype=np.int16).reshape(info.height, info.width)
    return values, GridGeometry.from_map_info(info)
