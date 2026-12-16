"""
Виявлення нової перешкоди (п. 8.4, FR-9) і критичної відстані (FR-10). Без ROS.

- Блокування: щонайменше min_points точок перешкод (LiDAR + карта) ближче
  blocking_distance до ще не пройденої частини шляху в межах lookahead метрів.
  blocking_distance менша за відступ 0,5 м, тож стіни, повз які шлях законно
  проходить, не спрацьовують.
- Критична відстань: промінь LiDAR у секторі ±half_angle навколо напрямку руху
  ближче critical_distance.
"""
from dataclasses import dataclass
import math

import numpy as np

IGNORE_RADIUS = 0.15  # м: точки ближче до дрона - корпус або шум


@dataclass(frozen=True)
class BlockageConfig:
    blocking_distance: float = 0.30
    lookahead: float = 5.0
    min_points: int = 3
    critical_distance: float = 0.40
    critical_half_angle: float = math.radians(30.0)


def scan_to_points(scan, pose):
    """Промені LaserScan -> точки (N, 2) у кадрі карти; pose = (x, y, yaw) сканера."""
    ranges, angles = scan_rays(scan)
    valid = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < scan.range_max)
    r, a = ranges[valid], angles[valid] + pose[2]
    return np.column_stack((pose[0] + r * np.cos(a), pose[1] + r * np.sin(a)))


def scan_rays(scan):
    ranges = np.asarray(scan.ranges, dtype=float)
    return ranges, scan.angle_min + scan.angle_increment * np.arange(ranges.size)


def path_ahead(path, position, target_index, lookahead):
    """Ламана від дрона через вершини target_index.. довжиною не більше lookahead."""
    out = [tuple(position)]
    left = lookahead
    for vertex in path[target_index:]:
        seg = math.dist(out[-1], vertex)
        if seg >= left:
            t = left / seg if seg > 0 else 0.0
            out.append((out[-1][0] + t * (vertex[0] - out[-1][0]),
                        out[-1][1] + t * (vertex[1] - out[-1][1])))
            break
        out.append(tuple(vertex))
        left -= seg
    return np.asarray(out, dtype=float)


def distances_to_polyline(points, polyline):
    """Відстань кожної точки (N, 2) до ламаної (M, 2)."""
    best = np.hypot(*(points - polyline[0]).T)
    for a, b in zip(polyline[:-1], polyline[1:]):
        ab = b - a
        t = np.clip((points - a) @ ab / max(float(ab @ ab), 1e-12), 0.0, 1.0)
        best = np.minimum(best, np.hypot(*(points - (a + t[:, None] * ab)).T))
    return best


def check_path(cfg, path, position, target_index, obstacle_points):
    """(заблоковано?, к-сть точок на шляху, мін. відстань до шляху, найближча точка)."""
    pts = np.asarray(obstacle_points, dtype=float).reshape(-1, 2)
    dist_to_drone = np.hypot(*(pts - np.asarray(position)).T)
    pts = pts[(dist_to_drone > IGNORE_RADIUS)
              & (dist_to_drone <= cfg.lookahead + cfg.blocking_distance)]
    if not path or pts.size == 0:
        return False, 0, math.inf, None
    d = distances_to_polyline(pts, path_ahead(path, position, target_index, cfg.lookahead))
    count = int(np.count_nonzero(d < cfg.blocking_distance))
    i = int(np.argmin(d))
    return count >= cfg.min_points, count, float(d[i]), tuple(pts[i])


def clearance_ahead(cfg, scan, heading):
    """Найменша дальність LiDAR у секторі навколо heading (кут у кадрі сканера)."""
    ranges, angles = scan_rays(scan)
    diff = np.abs((angles - heading + math.pi) % (2 * math.pi) - math.pi)
    valid = (np.isfinite(ranges) & (ranges > max(scan.range_min, IGNORE_RADIUS))
             & (ranges < scan.range_max) & (diff <= cfg.critical_half_angle))
    return float(ranges[valid].min()) if valid.any() else math.inf


def nearest_return(scan, pose):
    """Найближче відбиття LiDAR: (відстань, точка в кадрі карти) - метрика таблиці 7."""
    ranges, angles = scan_rays(scan)
    valid = np.isfinite(ranges) & (ranges > max(scan.range_min, IGNORE_RADIUS)) \
        & (ranges < scan.range_max)
    if not valid.any():
        return math.inf, None
    i = int(np.flatnonzero(valid)[np.argmin(ranges[valid])])
    a = angles[i] + pose[2]
    return float(ranges[i]), (pose[0] + ranges[i] * math.cos(a), pose[1] + ranges[i] * math.sin(a))
