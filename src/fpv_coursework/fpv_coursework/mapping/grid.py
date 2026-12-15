"""
Геометрія карти зайнятості: перетворення метри <-> клітинки.

Відповідає формулам (5)-(6) методичних вказівок:

    col = floor((x - origin_x) / resolution)
    row = floor((y - origin_y) / resolution)

Карта nav_msgs/OccupancyGrid зберігає клітинки по рядках: індекс у масиві
data дорівнює row * width + col, рядок 0 відповідає найменшому y.
Поворот origin карти не враховується: slam_toolbox публікує карту з нульовим
кутом, що перевіряє from_map_info.

Модуль не залежить від ROS, тому придатний для модульного тестування.
"""
from dataclasses import dataclass
import math
from typing import Optional, Tuple

Cell = Tuple[int, int]
Point = Tuple[float, float]

# Допуск для координат на межі клітинки: 0.3 / 0.1 у float дає 2.9999999999999996,
# і floor без допуску віднесе точку до сусідньої клітинки
_EDGE_EPS = 1e-9
# Найбільший кут origin карти, який вважаємо нульовим, рад
_MAX_ORIGIN_YAW = 1e-6


@dataclass(frozen=True)
class GridGeometry:
    """Розмір і положення карти у світі."""

    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int

    def __post_init__(self):
        if not self.resolution > 0.0:
            raise ValueError(f'resolution must be > 0, got {self.resolution}')
        if self.width < 0 or self.height < 0:
            raise ValueError(
                f'width and height must be >= 0, got {self.width}x{self.height}'
            )

    @classmethod
    def from_map_info(cls, info) -> 'GridGeometry':
        """Створює геометрію з nav_msgs/MapMetaData (або схожого об'єкта)."""
        orientation = info.origin.orientation
        yaw = 2.0 * math.atan2(orientation.z, orientation.w)
        if abs(math.remainder(yaw, 2.0 * math.pi)) > _MAX_ORIGIN_YAW:
            raise ValueError(f'rotated map origin is not supported (yaw={yaw:.4f} rad)')
        return cls(
            resolution=float(info.resolution),
            origin_x=float(info.origin.position.x),
            origin_y=float(info.origin.position.y),
            width=int(info.width),
            height=int(info.height),
        )

    def world_to_cell(self, x: float, y: float) -> Cell:
        """Клітинка (col, row), що містить точку (x, y); може бути поза картою."""
        col = math.floor((x - self.origin_x) / self.resolution + _EDGE_EPS)
        row = math.floor((y - self.origin_y) / self.resolution + _EDGE_EPS)
        return col, row

    def world_to_cell_checked(self, x: float, y: float) -> Optional[Cell]:
        """Як world_to_cell, але None для точки поза картою."""
        cell = self.world_to_cell(x, y)
        return cell if self.contains(cell) else None

    def cell_to_world(self, col: int, row: int) -> Point:
        """Координати центру клітинки (col, row), м."""
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def contains(self, cell: Cell) -> bool:
        """Чи лежить клітинка в межах карти."""
        col, row = cell
        return 0 <= col < self.width and 0 <= row < self.height

    def index(self, cell: Cell) -> int:
        """Індекс клітинки в масиві OccupancyGrid.data."""
        if not self.contains(cell):
            raise IndexError(f'cell {cell} is outside the {self.width}x{self.height} map')
        col, row = cell
        return row * self.width + col

    def meters_to_cells(self, distance: float) -> int:
        """Кількість клітинок, що повністю покриває відстань (округлення вгору)."""
        if distance < 0.0:
            raise ValueError(f'distance must be >= 0, got {distance}')
        return math.ceil(distance / self.resolution - _EDGE_EPS)
