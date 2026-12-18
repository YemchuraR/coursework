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


def test_speed_limit_and_slowdown_near_goal():
    vx, vy, speed, to_goal = follower([(0.0, 0.0), (10.0, 0.0)]).update((0.0, 0.0))
    assert (vx, vy, speed, to_goal) == pytest.approx((0.7, 0.0, 0.7, 10.0))
    assert follower([(0.0, 0.0), (10.0, 0.0)]).update((9.5, 0.0))[2] == pytest.approx(0.4)


def test_goal_tolerance_boundary():
    f = follower([(0.0, 0.0), (1.0, 0.0)])
    assert f.update((0.79, 0.0)) is not None
    assert f.update((0.8, 0.0)) is None             # рівно 0,20 м - досягнуто


def test_corner_slowdown_and_next_vertex():
    f = follower([(0.0, 0.0), (2.0, 0.0), (2.0, 5.0)])
    assert f.update((1.6, 0.0))[2] == pytest.approx(0.3)    # 0,4 м до повороту
    vx, vy, _, _ = f.update((1.8, 0.0))                     # до вершини - вздовж відрізка
    assert f.target == 1 and vx > 0 and vy == pytest.approx(0.0)
    vx, vy, _, _ = f.update((1.97, 0.02))                   # біля вершини - наступний відрізок
    assert f.target == 2 and vy > 0 and abs(vx) < vy
    f.update((2.1, 1.0))                                    # проєкція за вершиною
    assert f.target == 2


def test_aims_at_point_on_path_ahead():
    """Ціль - на лінії шляху за 0,3 м від проєкції: дрон повертається на шлях."""
    vx, vy, speed, _ = follower(LONG).update((1.0, 0.4))
    assert (vx / speed, vy / speed) == pytest.approx((0.6, -0.8))


def fly(path, start, steps=2000, dt=0.1, lag=0.3):
    """Політ за командами виконавця з інерцією (швидкість наздоганяє команду); траєкторія."""
    f, position, velocity, track = follower(path), start, (0.0, 0.0), [start]
    for _ in range(steps):
        command = f.update(position)
        if command is None:
            return track
        velocity = tuple(v + (c - v) * lag for v, c in zip(velocity, command[:2]))
        position = (position[0] + velocity[0] * dt, position[1] + velocity[1] * dt)
        track.append(position)
    raise AssertionError('goal not reached')


@pytest.mark.parametrize('path, obstacle, radius', [
    ([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)], (1.45, 0.55), 0.0),          # поворот 90 градусів
    ([(-2.39, 8.29), (-2.62, 7.68), (-2.6, 3.1)], (-1.8, 7.5), 0.3),    # перебудова в Т4
])
def test_corner_near_obstacle_keeps_safety_margin(path, obstacle, radius):
    """
    Вершина обходить перешкоду, план має відступ >= 0,5 м; дрон не зрізає кут
    (раніше - перемикання на наступну вершину за 0,3 м і політ навпростець) і не
    заходить у зону відступу 0,5 м.
    """
    track = fly(path, path[0])
    assert math.dist(track[-1], path[-1]) <= 0.2
    assert min(math.dist(p, obstacle) for p in track) - radius >= 0.5


def test_single_point_path():
    f = follower([(1.0, 1.0)])
    assert f.target == 0 and f.update((1.0, 1.0)) is None
    f = follower([(0.0, 0.0), (0.0, 0.0), (1.0, 0.0)])     # відрізок нульової довжини
    assert f.update((0.0, 0.0))[0] > 0 and f.target == 2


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
