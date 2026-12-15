"""Тести виявлення блокування шляху (п. 8.4) і критичної відстані (FR-10)."""
import math

import numpy as np
import pytest

from fpv_coursework.obstacles.blockage import (
    BlockageConfig, BlockageDetector, distances_to_polyline, min_range, path_ahead,
    scan_to_points,
)
from fpv_coursework.obstacles.stats import ObstacleStats

CFG = BlockageConfig(blocking_distance=0.3, lookahead=3.0, min_points=3,
                     critical_distance=0.4, critical_half_angle=math.radians(30))
PATH = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0)]


def cluster(x, y, n=5, spread=0.05):
    return np.array([(x + spread * math.cos(a), y + spread * math.sin(a))
                     for a in np.linspace(0, 2 * math.pi, n, endpoint=False)])


def detector():
    return BlockageDetector(CFG)


def test_obstacle_on_path_ahead_blocks():
    r = detector().check_path(PATH, (0.0, 0.0), 1, cluster(1.5, 0.0))
    assert r.blocked
    assert r.points_on_path == 5
    assert r.min_distance_to_path == pytest.approx(0.0, abs=0.06)
    assert r.nearest[0] == pytest.approx(1.5, abs=0.06)


def test_wall_alongside_path_does_not_block():
    """Стіна на відстані безпечного відступу (0,5 м) - законно поруч зі шляхом."""
    wall = np.array([(x, 0.5) for x in np.arange(0.0, 4.0, 0.05)])
    assert not detector().check_path(PATH, (0.0, 0.0), 1, wall).blocked


def test_obstacle_beyond_lookahead_ignored():
    assert not detector().check_path(PATH, (0.0, 0.0), 1, cluster(3.6, 0.0)).blocked
    # дрон наблизився - тепер у межах lookahead
    assert detector().check_path(PATH, (1.0, 0.0), 1, cluster(3.6, 0.0)).blocked


def test_obstacle_behind_drone_ignored():
    """Пройдена частина шляху не перевіряється."""
    assert not detector().check_path(PATH, (3.0, 0.0), 1, cluster(1.0, 0.0)).blocked


def test_lookahead_follows_turn():
    # після повороту на вершині (4; 0): 1 м до вершини + 2 м угору
    assert detector().check_path(PATH, (3.0, 0.0), 1, cluster(4.0, 1.5)).blocked
    assert not detector().check_path(PATH, (3.0, 0.0), 1, cluster(4.0, 2.5)).blocked


def test_too_few_points_is_noise():
    r = detector().check_path(PATH, (0.0, 0.0), 1, np.array([(1.5, 0.0), (1.6, 0.0)]))
    assert not r.blocked and r.points_on_path == 2


def test_points_at_drone_ignored():
    assert not detector().check_path(PATH, (0.0, 0.0), 1, cluster(0.0, 0.0, spread=0.1)).blocked


def test_empty_inputs():
    d = detector()
    assert not d.check_path(PATH, (0.0, 0.0), 1, np.empty((0, 2))).blocked
    assert not d.check_path([], (0.0, 0.0), 1, cluster(1.0, 0.0)).blocked


def test_path_ahead_truncated_at_lookahead():
    ahead = path_ahead(PATH, (1.0, 0.0), 1, 4.0)
    assert ahead.tolist() == [[1.0, 0.0], [4.0, 0.0], [4.0, 1.0]]
    assert path_ahead(PATH, (1.0, 0.0), 1, 1.0).tolist() == [[1.0, 0.0], [2.0, 0.0]]


def test_distances_to_polyline():
    poly = np.array([(0.0, 0.0), (2.0, 0.0)])
    d = distances_to_polyline(np.array([(1.0, 1.0), (3.0, 0.0), (-1.0, 0.0)]), poly)
    assert d.tolist() == pytest.approx([1.0, 1.0, 1.0])
    assert distances_to_polyline(np.array([(3.0, 4.0)]), np.array([(0.0, 0.0)]))[0] == 5.0


def test_scan_to_points_uses_pose_and_filters_invalid():
    ranges = [1.0, float('inf'), 0.05, 2.0, 20.0]
    pts = scan_to_points(ranges, 0.0, math.pi / 2, 0.08, 10.0, (1.0, 1.0, math.pi / 2))
    # промінь 0 (кут 0 + yaw 90°) -> (1; 2); промінь 3 (270° + 90° = 360°) -> (3; 1)
    assert np.allclose(pts, [[1.0, 2.0], [3.0, 1.0]])


def scan(front, n=360):
    """Скан з усіма променями 5 м, крім сектора ±10° навколо 0 рад = front."""
    angles = np.linspace(-math.pi, math.pi, n, endpoint=False)
    ranges = np.where(np.abs(angles) <= math.radians(10), front, 5.0)
    return ranges, -math.pi, 2 * math.pi / n


def test_critical_distance_in_motion_direction():
    ranges, a0, inc = scan(front=0.35)
    d = detector()
    ahead = d.clearance_ahead(ranges, a0, inc, 0.08, 10.0, heading=0.0)
    assert ahead == pytest.approx(0.35) and d.too_close(ahead)
    sideways = d.clearance_ahead(ranges, a0, inc, 0.08, 10.0, heading=math.pi / 2)
    assert sideways == pytest.approx(5.0) and not d.too_close(sideways)
    # кут навколо ±pi коректно загортається
    back = d.clearance_ahead(ranges, a0, inc, 0.08, 10.0, heading=2 * math.pi)
    assert back == pytest.approx(0.35)


def test_min_range_and_stats():
    assert min_range([0.05, 0.9, float('inf'), 3.0], 0.08, 10.0) == 0.9
    assert min_range([], 0.08, 10.0) == math.inf
    stats = ObstacleStats()
    assert 'no stops' in stats.summary()
    stats.observe_lidar(1.2)
    stats.observe_lidar(0.8)
    stats.stop_durations += [1.0, 2.5]
    assert stats.min_lidar_distance == 0.8
    assert '2 stops, total 3.5 s, max 2.5 s' in stats.summary()


@pytest.mark.parametrize('kwargs', [
    dict(blocking_distance=0.0), dict(lookahead=0.0), dict(min_points=0),
    dict(critical_distance=-1.0), dict(critical_half_angle=0.0),
])
def test_invalid_config(kwargs):
    with pytest.raises(ValueError):
        BlockageConfig(**kwargs)
