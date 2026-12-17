"""Рух за шляхом: обмеження 0,7 м/с, сповільнення (FR-7), допуск 0,20 м (FR-8)."""
import pytest

from conftest import params
from fpv_coursework.follower import PathFollower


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
    vx, vy, _, _ = f.update((1.8, 0.0))                     # вершину пройдено
    assert f.target == 2 and vy > 0 and abs(vx) < vy


def test_single_point_path():
    f = follower([(1.0, 1.0)])
    assert f.target == 0 and f.update((1.0, 1.0)) is None
