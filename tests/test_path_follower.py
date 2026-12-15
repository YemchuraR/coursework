"""Тести виконавця шляху: обмеження швидкості, сповільнення, допуск, вершини."""
import math

import pytest

from fpv_coursework.follower.path_follower import FollowerConfig, PathFollower

CFG = FollowerConfig(max_speed=0.7, speed_gain=0.8, goal_tolerance=0.2,
                     vertex_tolerance=0.3, corner_speed=0.3, corner_radius=0.5)


def follower(path, cfg=CFG):
    f = PathFollower(cfg)
    f.set_path(path)
    return f


def test_speed_never_exceeds_max():
    f = follower([(0.0, 0.0), (20.0, 0.0)])
    cmd = f.update((0.0, 0.0))
    assert cmd.speed == pytest.approx(0.7)
    assert math.hypot(cmd.vx, cmd.vy) == pytest.approx(0.7)
    assert cmd.vx > 0 and cmd.vy == pytest.approx(0.0)


def test_speed_decreases_near_goal():
    f = follower([(0.0, 0.0), (5.0, 0.0)])
    far = f.update((0.0, 0.0)).speed
    near = f.update((4.5, 0.0)).speed
    assert near == pytest.approx(0.8 * 0.5)
    assert near < far


def test_goal_reached_within_tolerance_gives_zero_command():
    f = follower([(0.0, 0.0), (5.0, 0.0)])
    cmd = f.update((4.85, 0.1))
    assert cmd.goal_reached
    assert (cmd.vx, cmd.vy, cmd.speed) == (0.0, 0.0, 0.0)


def test_not_reached_just_outside_tolerance():
    f = follower([(0.0, 0.0), (5.0, 0.0)])
    cmd = f.update((4.79, 0.0))
    assert not cmd.goal_reached and cmd.speed > 0


def test_direction_towards_current_vertex():
    f = follower([(0.0, 0.0), (0.0, 3.0), (3.0, 3.0)])
    cmd = f.update((0.0, 0.0))
    assert cmd.target_index == 1
    assert cmd.vx == pytest.approx(0.0) and cmd.vy > 0


def test_switches_to_next_vertex_within_vertex_tolerance():
    f = follower([(0.0, 0.0), (0.0, 3.0), (3.0, 3.0)])
    cmd = f.update((0.0, 2.8))
    assert cmd.target_index == 2
    assert cmd.vx > 0


def test_slows_down_before_corner():
    f = follower([(0.0, 0.0), (0.0, 3.0), (10.0, 3.0)])
    far = f.update((0.0, 0.0)).speed
    near_corner = f.update((0.0, 2.6)).speed  # 0.4 м до повороту (< corner_radius)
    assert far == pytest.approx(0.7)
    assert near_corner == pytest.approx(0.3)


def test_remaining_path_is_measured_along_path():
    f = follower([(0.0, 0.0), (0.0, 3.0), (4.0, 3.0)])
    cmd = f.update((0.0, 1.0))
    assert cmd.remaining_path == pytest.approx(2.0 + 4.0)
    assert cmd.distance_to_goal == pytest.approx(math.hypot(4.0, 2.0))


def test_single_point_path():
    f = follower([(1.0, 1.0)])
    assert f.update((1.05, 1.0)).goal_reached
    assert not f.update((2.0, 1.0)).goal_reached


def test_update_without_path_raises():
    with pytest.raises(RuntimeError):
        PathFollower(CFG).update((0.0, 0.0))


def test_clear_and_empty_path():
    f = follower([(0.0, 0.0), (1.0, 0.0)])
    f.clear()
    assert not f.has_path
    with pytest.raises(ValueError):
        f.set_path([])


@pytest.mark.parametrize('kwargs', [
    dict(max_speed=0.0), dict(speed_gain=-1.0), dict(goal_tolerance=0.0),
    dict(corner_speed=0.8), dict(corner_radius=-0.1), dict(vertex_tolerance=0.0),
])
def test_invalid_config(kwargs):
    with pytest.raises(ValueError):
        FollowerConfig(**kwargs)


def test_simulated_flight_reaches_goal_without_exceeding_speed():
    """Проста кінематика: позиція += v * dt; дрон доходить до цілі в допуску."""
    path = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (5.0, 3.0)]
    f = follower(path)
    position, dt = (0.0, 0.0), 0.1
    for _ in range(1000):
        cmd = f.update(position)
        if cmd.goal_reached:
            break
        assert cmd.speed <= 0.7 + 1e-9
        position = (position[0] + cmd.vx * dt, position[1] + cmd.vy * dt)
    assert cmd.goal_reached
    assert math.dist(position, path[-1]) <= 0.2
