"""
Виявлення блокування шляху і небезпечного зближення (без ROS).

- Блокування (п. 8.4, FR-9): точки перешкод (з LiDAR і/або зайняті клітинки
  карти) ближче за blocking_distance до ще не пройденої частини шляху в межах
  lookahead метрів від дрона. blocking_distance менша за безпечний відступ
  (шлях планується щонайменше на відступ від стін), тож стіни, повз які шлях
  законно проходить, блокуванням не вважаються.
- Критична відстань (FR-10): найближчий промінь LiDAR у секторі ±half_angle
  навколо напрямку руху ближче за critical_distance.
"""
from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

import numpy as np

Point = Tuple[float, float]


@dataclass(frozen=True)
class BlockageConfig:
    blocking_distance: float = 0.30   # м, перешкода «на шляху»
    lookahead: float = 3.0            # м уздовж шляху від дрона
    min_points: int = 3               # точок, щоб не реагувати на одиничний шум
    critical_distance: float = 0.40   # м, FR-10
    critical_half_angle: float = math.radians(30.0)
    ignore_radius: float = 0.15       # м, точки ближче до дрона - корпус/шум

    def __post_init__(self):
        if not 0.0 < self.blocking_distance:
            raise ValueError('blocking_distance must be > 0')
        if not 0.0 < self.lookahead:
            raise ValueError('lookahead must be > 0')
        if self.min_points < 1:
            raise ValueError('min_points must be >= 1')
        if not 0.0 < self.critical_distance:
            raise ValueError('critical_distance must be > 0')
        if not 0.0 < self.critical_half_angle <= math.pi:
            raise ValueError('critical_half_angle must be in (0, pi]')


@dataclass(frozen=True)
class BlockageReport:
    blocked: bool
    points_on_path: int          # точок перешкод ближче blocking_distance
    min_distance_to_path: float  # м, найближча точка перешкоди до шляху попереду
    nearest: Optional[Point]     # найближча до шляху точка перешкоди


def scan_to_points(ranges: Sequence[float], angle_min: float, angle_increment: float,
                   range_min: float, range_max: float,
                   pose: Tuple[float, float, float]) -> np.ndarray:
    """Промені LaserScan -> точки (N, 2) у кадрі карти; pose = (x, y, yaw) сканера."""
    r = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(r.size)
    valid = np.isfinite(r) & (r > range_min) & (r < range_max)
    r, angles = r[valid], angles[valid] + pose[2]
    return np.column_stack((pose[0] + r * np.cos(angles), pose[1] + r * np.sin(angles)))


def path_ahead(path: Sequence[Point], position: Point, target_index: int,
               lookahead: float) -> np.ndarray:
    """Ламана від дрона через вершини target_index.. довжиною не більше lookahead."""
    out = [tuple(position)]
    left = lookahead
    for vertex in path[max(target_index, 0):]:
        seg = math.dist(out[-1], vertex)
        if seg >= left:
            t = left / seg if seg > 0 else 0.0
            a = out[-1]
            out.append((a[0] + t * (vertex[0] - a[0]), a[1] + t * (vertex[1] - a[1])))
            break
        out.append(tuple(vertex))
        left -= seg
    return np.asarray(out, dtype=float)


def distances_to_polyline(points: np.ndarray, polyline: np.ndarray) -> np.ndarray:
    """Відстань кожної точки (N, 2) до ламаної (M, 2)."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    if points.size == 0:
        return np.empty(0)
    if len(polyline) == 1:
        return np.hypot(*(points - polyline[0]).T)
    best = np.full(len(points), np.inf)
    for a, b in zip(polyline[:-1], polyline[1:]):
        ab = b - a
        denom = float(ab @ ab)
        t = np.zeros(len(points)) if denom == 0 else np.clip((points - a) @ ab / denom, 0, 1)
        proj = a + t[:, None] * ab
        best = np.minimum(best, np.hypot(*(points - proj).T))
    return best


class BlockageDetector:
    def __init__(self, config: BlockageConfig):
        self.config = config

    def check_path(self, path: Sequence[Point], position: Point, target_index: int,
                   obstacle_points: np.ndarray) -> BlockageReport:
        """Чи лежать перешкоди на ще не пройденій частині шляху попереду."""
        cfg = self.config
        pts = np.asarray(obstacle_points, dtype=float).reshape(-1, 2)
        if len(path) == 0 or pts.size == 0:
            return BlockageReport(False, 0, math.inf, None)
        pos = np.asarray(position, dtype=float)
        pts = pts[np.hypot(*(pts - pos).T) > cfg.ignore_radius]
        # Грубий відбір: лише точки в колі досяжності lookahead
        pts = pts[np.hypot(*(pts - pos).T) <= cfg.lookahead + cfg.blocking_distance]
        if pts.size == 0:
            return BlockageReport(False, 0, math.inf, None)
        ahead = path_ahead(path, position, target_index, cfg.lookahead)
        d = distances_to_polyline(pts, ahead)
        i = int(np.argmin(d))
        count = int(np.count_nonzero(d < cfg.blocking_distance))
        return BlockageReport(count >= cfg.min_points, count, float(d[i]),
                              (float(pts[i, 0]), float(pts[i, 1])))

    def clearance_ahead(self, ranges: Sequence[float], angle_min: float,
                        angle_increment: float, range_min: float, range_max: float,
                        heading: float) -> float:
        """Найменша дальність LiDAR у секторі навколо heading (кут у кадрі сканера)."""
        r = np.asarray(ranges, dtype=float)
        if r.size == 0:
            return math.inf
        angles = angle_min + angle_increment * np.arange(r.size)
        diff = np.abs((angles - heading + math.pi) % (2 * math.pi) - math.pi)
        valid = (np.isfinite(r) & (r > max(range_min, self.config.ignore_radius))
                 & (r < range_max) & (diff <= self.config.critical_half_angle))
        return float(r[valid].min()) if np.any(valid) else math.inf

    def too_close(self, clearance: float) -> bool:
        return clearance < self.config.critical_distance


def min_range(ranges: Sequence[float], range_min: float, range_max: float) -> float:
    """Мінімальна відстань до перешкод за LiDAR (метрика таблиці 7)."""
    r = np.asarray(ranges, dtype=float)
    valid = np.isfinite(r) & (r > range_min) & (r < range_max)
    return float(r[valid].min()) if np.any(valid) else math.inf
