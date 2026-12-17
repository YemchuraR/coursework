"""Перешкода на шляху (п. 8.4, FR-9) і критична відстань за LiDAR (FR-10)."""
import math

import numpy as np

IGNORE_RADIUS = 0.15  # м: точки ближче до дрона - корпус або шум


def scan_rays(scan):
    """(дальності, кути в кадрі сканера) валідних променів LaserScan."""
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + scan.angle_increment * np.arange(ranges.size)
    valid = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < scan.range_max)
    return ranges[valid], angles[valid]


def scan_to_points(scan, pose):
    """Точки скану (N, 2) у кадрі карти; pose = (x, y, yaw) сканера."""
    ranges, angles = scan_rays(scan)
    angles = angles + pose[2]
    return np.column_stack((pose[0] + ranges * np.cos(angles),
                            pose[1] + ranges * np.sin(angles)))


def nearest(scan, heading=0.0, half_angle=math.pi):
    """Найменша дальність LiDAR у секторі ±half_angle навколо heading (кадр сканера)."""
    ranges, angles = scan_rays(scan)
    diff = np.abs((angles - heading + math.pi) % (2 * math.pi) - math.pi)
    ranges = ranges[(ranges > IGNORE_RADIUS) & (diff <= half_angle)]
    return float(ranges.min()) if ranges.size else math.inf


def distances_to_polyline(points, polyline):
    """Відстань кожної точки (N, 2) до ламаної (M, 2)."""
    best = np.hypot(*(points - polyline[0]).T)
    for a, b in zip(polyline[:-1], polyline[1:]):
        ab = b - a
        t = np.clip((points - a) @ ab / max(float(ab @ ab), 1e-12), 0.0, 1.0)
        best = np.minimum(best, np.hypot(*(points - (a + t[:, None] * ab)).T))
    return best


def check_path(cfg, path, position, target, obstacles):
    """
    (заблоковано?, к-сть точок біля шляху, мін. відстань до шляху, найближча точка).

    Точки перешкод у межах blockage_lookahead від дрона, ближчі за blocking_distance до
    ще не пройденої частини шляху; blocking_distance < відступу - стіни біля шляху не рахуються.
    """
    pts = np.asarray(obstacles, dtype=float).reshape(-1, 2)
    to_drone = np.hypot(*(pts - np.asarray(position)).T)
    pts = pts[(to_drone > IGNORE_RADIUS)
              & (to_drone <= cfg.blockage_lookahead + cfg.blocking_distance)]
    if not path or pts.size == 0:
        return False, 0, math.inf, None
    d = distances_to_polyline(pts, np.array([position] + list(path[target:]), dtype=float))
    count = int(np.count_nonzero(d < cfg.blocking_distance))
    i = int(np.argmin(d))
    return count >= cfg.blockage_min_points, count, float(d[i]), tuple(pts[i])
