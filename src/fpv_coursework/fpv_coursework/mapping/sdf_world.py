"""
Еталонна карта стін зі світу Gazebo (SDF): перевірка маршруту без SLAM.

Підтримуються моделі з ланками і колізіями-боксами (як у maze.sdf).
Кути в <pose degrees="true"> - у градусах, інакше - у радіанах (специфікація SDF).
Враховуються лише поворот навколо Z і положення в площині XY.
"""
from dataclasses import dataclass
import math
from types import SimpleNamespace
from typing import List, Sequence, Tuple
import xml.etree.ElementTree as ET

import numpy as np

from .grid import GridGeometry
from .inflation import FREE, OCCUPIED

Pose2D = Tuple[float, float, float]  # x, y, yaw (рад)


@dataclass(frozen=True)
class Box:
    """Прямокутник стіни в площині: центр, кут, розміри (м)."""

    x: float
    y: float
    yaw: float
    size_x: float
    size_y: float

    def distance(self, px: float, py: float) -> float:
        """Відстань від точки до прямокутника (0 усередині)."""
        dx, dy = px - self.x, py - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        ox = max(abs(lx) - self.size_x / 2.0, 0.0)
        oy = max(abs(ly) - self.size_y / 2.0, 0.0)
        return math.hypot(ox, oy)

    def distance_array(self, px: np.ndarray, py: np.ndarray) -> np.ndarray:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = px - self.x, py - self.y
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        ox = np.maximum(np.abs(lx) - self.size_x / 2.0, 0.0)
        oy = np.maximum(np.abs(ly) - self.size_y / 2.0, 0.0)
        return np.hypot(ox, oy)


@dataclass(frozen=True)
class Circle:
    """Вертикальний циліндр (перешкода spawn_obstacle.sh) у площині."""

    x: float
    y: float
    radius: float

    def distance(self, px: float, py: float) -> float:
        return max(math.hypot(px - self.x, py - self.y) - self.radius, 0.0)

    def distance_array(self, px: np.ndarray, py: np.ndarray) -> np.ndarray:
        return np.maximum(np.hypot(px - self.x, py - self.y) - self.radius, 0.0)


def parse_pose(element) -> Pose2D:
    pose = element.find('pose')
    if pose is None or not (pose.text or '').strip():
        return 0.0, 0.0, 0.0
    values = [float(v) for v in pose.text.split()]
    values += [0.0] * (6 - len(values))
    yaw = values[5]
    if pose.get('degrees', 'false').strip().lower() in ('true', '1'):
        yaw = math.radians(yaw)
    return values[0], values[1], yaw


def compose(a: Pose2D, b: Pose2D) -> Pose2D:
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def load_walls(sdf_text: str, max_size: float = 50.0) -> List[Box]:
    """Бокси-колізії всіх моделей; бокси, більші за max_size (підлога), пропускаються."""
    root = ET.fromstring(sdf_text)
    walls = []
    for model in root.iter('model'):
        model_pose = parse_pose(model)
        for link in model.findall('link'):
            link_pose = compose(model_pose, parse_pose(link))
            for collision in link.findall('collision'):
                size = collision.find('geometry/box/size')
                if size is None:
                    continue
                sx, sy, _ = (float(v) for v in size.text.split())
                if max(sx, sy) > max_size:
                    continue
                x, y, yaw = compose(link_pose, parse_pose(collision))
                walls.append(Box(x, y, yaw, sx, sy))
    return walls


def distance_to_walls(walls: Sequence[Box], x: float, y: float) -> float:
    return min((w.distance(x, y) for w in walls), default=math.inf)


def rasterize(walls: Sequence[Box], geometry: GridGeometry) -> np.ndarray:
    """
    Сітка OccupancyGrid зі стін.

    Клітинка зайнята, якщо стіна ближче за половину клітинки від її центру
    (консервативно: тонка стіна не «провалюється» між центрами).
    """
    g = geometry
    xs = g.origin_x + (np.arange(g.width) + 0.5) * g.resolution
    ys = g.origin_y + (np.arange(g.height) + 0.5) * g.resolution
    px, py = np.meshgrid(xs, ys)  # [row = y, col = x]
    grid = np.full((g.height, g.width), FREE, dtype=np.int16)
    half = g.resolution / 2.0
    for w in walls:
        grid[w.distance_array(px, py) <= half] = OCCUPIED
    return grid


class WorldMap:
    """Об'єкт із полями як у nav_msgs/OccupancyGrid (info, data) - для MapPathPlanner."""

    def __init__(self, walls: Sequence[Box], geometry: GridGeometry):
        self.walls = list(walls)
        self.geometry = geometry
        self.grid = rasterize(walls, geometry)
        self.info = SimpleNamespace(
            resolution=geometry.resolution, width=geometry.width, height=geometry.height,
            origin=SimpleNamespace(
                position=SimpleNamespace(x=geometry.origin_x, y=geometry.origin_y, z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
        self.data = self.grid.ravel().tolist()


def world_map(walls: Sequence[Box], bounds: Tuple[float, float, float, float],
              resolution: float = 0.05) -> WorldMap:
    xmin, ymin, xmax, ymax = bounds
    geometry = GridGeometry(resolution, xmin, ymin,
                            int(math.ceil((xmax - xmin) / resolution)),
                            int(math.ceil((ymax - ymin) / resolution)))
    return WorldMap(walls, geometry)
