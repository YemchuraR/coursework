"""Перешкода на шляху (п. 8.4, FR-9) і критична відстань за LiDAR (FR-10)."""
import math
from types import SimpleNamespace as NS

import pytest

from conftest import params
from fpv_coursework.obstacles import check_path, nearest, scan_to_points

LONG = [(0.0, 0.0), (10.0, 0.0)]


def cluster(x, y):
    return [(x + dx, y + dy) for dx in (-0.05, 0.0, 0.05) for dy in (-0.05, 0.05)]


@pytest.mark.parametrize('path, points', [
    (LONG, cluster(2.0, 0.1)),
    ([(0.0, 0.0), (2.0, 0.0), (2.0, 3.0)], cluster(2.1, 1.5)),   # після повороту
])
def test_obstacle_on_path_blocks(path, points):
    blocked, count, distance, nearest_point = check_path(params(), path, (0.0, 0.0), 1, points)
    assert blocked and count == 6 and distance == pytest.approx(0.05)
    assert nearest_point in points


@pytest.mark.parametrize('points', [
    cluster(2.0, 0.4),                # стіна вздовж шляху, далі blocking_distance
    cluster(5.6, 0.0),                # за lookahead 5 м
    cluster(-1.0, 0.0),               # позаду дрона
    [(2.0, 0.0), (2.05, 0.0)],        # 2 точки < blockage_min_points - шум
    [(0.1, 0.0)] * 5,                 # біля самого дрона - корпус
    [],
])
def test_not_a_blockage(points):
    assert not check_path(params(), LONG, (0.0, 0.0), 1, points)[0]


def test_scan_points_and_nearest_in_sector():
    scan = NS(ranges=[1.0, math.inf, 0.05, 2.0], angle_min=0.0, angle_increment=math.pi / 2,
              range_min=0.08, range_max=10.0)
    points = scan_to_points(scan, (1.0, 1.0, math.pi / 2))   # невалідні промені відкинуто
    assert points.ravel().tolist() == pytest.approx([1.0, 2.0, 3.0, 1.0])
    assert nearest(scan) == 1.0
    assert nearest(scan, 1.5 * math.pi, 0.1) == 2.0
    assert nearest(scan, math.pi, 0.1) == math.inf     # у секторі лише промінь 0,05 м
