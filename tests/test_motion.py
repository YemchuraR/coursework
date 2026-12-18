"""Рух за шляхом (FR-7, FR-8) і перешкоди: блокування шляху (п. 8.4, FR-9), FR-10."""
import math
from types import SimpleNamespace as NS

import pytest

from conftest import params
from fpv_coursework.follower import PathFollower
from fpv_coursework.obstacles import check_path, nearest, scan_to_points

LONG = [(0.0, 0.0), (10.0, 0.0)]


def follower(path):
    f = PathFollower(params())
    f.set_path(path)
    return f


def test_speed_goal_tolerance_and_corner():
    assert follower(LONG).update((0.0, 0.0)) == pytest.approx((0.7, 0.0, 0.7, 10.0))
    assert follower(LONG).update((9.79, 0.0))[2] == pytest.approx(0.168)
    assert follower(LONG).update((9.8, 0.0)) is None        # рівно 0,20 м - досягнуто
    f = follower([(0.0, 0.0), (2.0, 0.0), (2.0, 5.0)])
    assert f.update((1.6, 0.0))[2] == pytest.approx(0.3)    # сповільнення перед поворотом
    assert f.update((1.97, 0.02))[1] > 0 and f.target == 2  # біля вершини - наступний відрізок
    f = follower([(0.0, 0.0), (0.0, 0.0), (1.0, 0.0)])      # відрізок нульової довжини
    assert f.update((0.0, 0.0))[0] > 0 and f.target == 2


def test_corner_near_obstacle_keeps_safety_margin():
    """Перебудова в Т4: план із відступом 0,52 м, дрон з інерцією не зрізає кут."""
    path, velocity, track = [(-2.39, 8.29), (-2.62, 7.68), (-2.6, 3.1)], (0.0, 0.0), []
    f, position = follower(path), path[0]
    while (command := f.update(position)) is not None and len(track) < 2000:
        velocity = tuple(v + (c - v) * 0.3 for v, c in zip(velocity, command[:2]))
        position = (position[0] + velocity[0] * 0.1, position[1] + velocity[1] * 0.1)
        track.append(position)
    assert command is None and min(math.dist(p, (-1.8, 7.5)) - 0.3 for p in track) >= 0.5


def cluster(x, y):
    return [(x + dx, y + dy) for dx in (-0.05, 0.0, 0.05) for dy in (-0.05, 0.05)]


def test_obstacle_on_path_blocks_and_false_alarms():
    blocked, count, distance, _ = check_path(params(), LONG, (0.0, 0.0), 1, cluster(2.0, 0.1))
    assert blocked and count == 6 and distance == pytest.approx(0.05)
    for points in (cluster(2.0, 0.4), cluster(-1.0, 0.0), [(2.0, 0.0), (2.05, 0.0)], []):
        assert not check_path(params(), LONG, (0.0, 0.0), 1, points)[0]   # стіна, позаду, шум


def test_scan_points_and_nearest_in_sector():
    scan = NS(ranges=[1.0, math.inf, 0.05, 2.0], angle_min=0.0, angle_increment=math.pi / 2,
              range_min=0.08, range_max=10.0)
    points = scan_to_points(scan, (1.0, 1.0, math.pi / 2))   # невалідні промені відкинуто
    assert points.ravel().tolist() == pytest.approx([1.0, 2.0, 3.0, 1.0])
    assert nearest(scan) == 1.0 and nearest(scan, math.pi, 0.1) == math.inf
