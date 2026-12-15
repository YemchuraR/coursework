"""Тести стану FLYING з фіктивним вузлом (без ROS): точки, посадка, FR-12."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')  # handlers імпортують модулі вузла

from fpv_coursework.flight_state import FlightState  # noqa: E402
from fpv_coursework.follower.path_follower import FollowerConfig  # noqa: E402
from fpv_coursework.handlers.flying import FlyingHandler  # noqa: E402
from fpv_coursework.mission.recorder import MissionRecorder  # noqa: E402
from fpv_coursework.obstacles.blockage import (  # noqa: E402
    BlockageConfig, distances_to_polyline,
)

N_RAYS = 360


class FakeLogger:
    def __getattr__(self, name):
        return lambda *a, **k: None


class FakePlanner:
    """Пряма до цілі; якщо на ній перешкода - обхід через точку збоку (або немає шляху)."""

    def __init__(self, ok=True, can_detour=True):
        self.ok = ok
        self.can_detour = can_detour
        self.calls = 0

    @staticmethod
    def clear(points, obstacles, margin=0.6):
        obstacles = np.asarray(obstacles, dtype=float).reshape(-1, 2)
        return obstacles.size == 0 or distances_to_polyline(
            obstacles, np.asarray(points, dtype=float)).min() > margin

    def plan_on_map(self, map_msg, start, goal, obstacle_points=()):
        self.calls += 1
        metrics = SimpleNamespace(path_length_m=1.0, raw_path_length_m=1.0, turns=0,
                                  expanded_cells=1, planning_time_ms=1.0, straight_moves=1,
                                  diagonal_moves=0, unknown_cells_on_path=0, waypoints=2)
        points = [start, goal]
        ok = self.ok
        if ok and not self.clear(points, obstacle_points):
            ok = False
            if self.can_detour:
                for side in (1.5, -1.5):
                    mid = ((start[0] + goal[0]) / 2, (start[1] + goal[1]) / 2 + side)
                    if self.clear([start, mid, goal], obstacle_points):
                        points, ok = [start, mid, goal], True
                        break
        status = SimpleNamespace(name='OK' if ok else 'NO_PATH')
        return SimpleNamespace(ok=ok, status=status, message='blocked', points=points,
                               metrics=metrics)


class FakeNode:
    def __init__(self, waypoints, planner_ok=True):
        self.t = 0.0
        self.position = (0.0, 0.0)
        self.state = FlightState.FLYING
        self.status = SimpleNamespace(armed=True)
        self.route = SimpleNamespace(name='T', absolute=lambda start: waypoints)
        self.route_start = (0.0, 0.0)
        self.map_msg = object()
        self.map_planner = FakePlanner(planner_ok)
        self.follower_config = FollowerConfig()
        self.waypoint_hold_time = 1.0
        self.replan_period = 2.0
        self.no_path_timeout = 10.0
        self.position_timeout = 2.0
        self.commands = []
        self.abort_reason = None
        self.recorder = MissionRecorder({'smoothing': 'test'})
        self.obstacles = np.empty((0, 2))
        self.blockage_config = BlockageConfig(lookahead=3.0)
        self.blocked_wait_time = 1.0
        self.blocked_timeout = 6.0
        self.scan_timeout = 2.0
        self.use_lidar_in_planning = True
        self.scan = None

    # --- імітація LiDAR: 360 променів із точок перешкод ---

    def update_scan(self):
        ranges = np.full(N_RAYS, np.inf)
        rel = self.obstacles - np.asarray(self.position)
        for dist, angle in zip(np.hypot(*rel.T), np.arctan2(rel[:, 1], rel[:, 0])):
            i = int(round((angle + math.pi) / (2 * math.pi) * N_RAYS)) % N_RAYS
            ranges[i] = min(ranges[i], dist)
        self.scan = SimpleNamespace(ranges=ranges, angle_min=-math.pi,
                                    angle_increment=2 * math.pi / N_RAYS,
                                    range_min=0.08, range_max=10.0)

    def scan_age(self):
        return 0.0

    def lidar_obstacles(self):
        return self.obstacles.copy(), (self.position[0], self.position[1], 0.0)

    def map_obstacles(self):
        return np.empty((0, 2))

    def now_sec(self):
        return self.t

    def map_position(self):
        return self.position

    def send_velocity(self, vx, vy):
        self.commands.append((vx, vy))

    def publish_path(self, points):
        pass

    def get_logger(self):
        return FakeLogger()

    def abort(self, reason):
        self.abort_reason = reason
        self.state = FlightState.LANDING

    def fail(self, message):
        self.state = FlightState.ERROR


def run(node, handler, seconds, dt=0.1, on_tick=None):
    for _ in range(int(seconds / dt)):
        if node.state != FlightState.FLYING:
            break
        if on_tick:
            on_tick(node)
        node.update_scan()
        handler.handle(node)
        vx, vy = node.commands[-1]
        node.position = (node.position[0] + vx * dt, node.position[1] + vy * dt)
        node.t += dt


def test_visits_all_waypoints_then_lands():
    node = FakeNode([(1.0, 0.0), (1.0, 1.0), (0.0, 1.0)])
    handler = FlyingHandler()
    run(node, handler, 60.0)
    assert node.state == FlightState.LANDING
    assert len(handler.mission.results) == 3
    assert all(r.error <= 0.2 for r in handler.mission.results)
    assert max(abs(complex(*c)) for c in node.commands) <= 0.7 + 1e-9
    assert node.commands[-1] == (0.0, 0.0)
    assert node.abort_reason is None
    # запис для експериментів
    data = node.recorder.to_dict()
    assert [s['label'] for s in data['segments']] == ['P1', 'P2', 'P3']
    assert all(s['reached'] and s['error_m'] <= 0.2 for s in data['segments'])
    assert data['segments'][0]['plans'][0]['status'] == 'ok'
    assert 3.0 - 3 * 0.2 - 0.05 <= data['flown_m'] <= 3.0  # кожна точка - в межах допуску
    assert {'route_start', 'route_end'} <= set(data['times'])
    assert data['obstacles']['plans'] >= 3


def test_no_path_lands_after_timeout_and_retries_rarely():
    node = FakeNode([(1.0, 0.0)], planner_ok=False)
    handler = FlyingHandler()
    run(node, handler, 30.0)
    assert node.state == FlightState.LANDING
    assert 10.0 < node.t < 13.0
    assert node.map_planner.calls <= 7  # раз на replan_period, не на кожному такті
    assert set(node.commands) == {(0.0, 0.0)}
    assert 'no path to P1' in node.abort_reason


def test_lost_position_lands():
    node = FakeNode([(5.0, 0.0)])
    handler = FlyingHandler()
    run(node, handler, 1.0)
    node.map_position = lambda: None
    run(node, handler, 5.0)
    assert node.state == FlightState.LANDING
    assert 'no position' in node.abort_reason


def wall(x, y0, y1, step=0.05):
    return np.array([(x, y) for y in np.arange(y0, y1 + 1e-9, step)])


def test_obstacle_on_path_stop_replan_continue():
    """Т4 у мініатюрі: перешкода з'являється на шляху -> зупинка -> обхід -> P1."""
    node = FakeNode([(6.0, 0.0)])
    handler = FlyingHandler()

    def spawn(n):
        if n.t >= 2.0 and n.obstacles.size == 0:
            n.obstacles = wall(3.5, -0.3, 0.3)  # поперек шляху, попереду дрона

    run(node, handler, 60.0, on_tick=spawn)
    assert node.state == FlightState.LANDING and node.abort_reason is None
    assert handler.mission.results[0].error <= 0.2
    stats = handler.stats
    assert stats.blockages >= 1 and stats.blockage_replans >= 1
    assert stats.stop_durations[0] >= node.blocked_wait_time
    assert stats.min_lidar_distance > 0.4  # обхід не підходить до перешкоди впритул


def test_drone_stops_while_blocked():
    node = FakeNode([(6.0, 0.0)])
    node.map_planner = FakePlanner(can_detour=False)
    handler = FlyingHandler()

    def spawn(n):
        if n.t >= 2.0 and n.obstacles.size == 0:
            n.obstacles = wall(3.5, -0.3, 0.3)

    run(node, handler, 2.6, on_tick=spawn)
    assert handler.blocked_since is not None
    assert node.commands[-1] == (0.0, 0.0)


def test_no_path_after_blockage_aborts():
    node = FakeNode([(6.0, 0.0)])
    node.map_planner = FakePlanner(can_detour=False)
    handler = FlyingHandler()

    def spawn(n):
        if n.t >= 2.0 and n.obstacles.size == 0:
            n.obstacles = wall(3.5, -0.3, 0.3)

    run(node, handler, 30.0, on_tick=spawn)
    assert node.state == FlightState.LANDING
    assert 'after blockage' in node.abort_reason
    assert handler.stats.blockages == 1 and handler.stats.blockage_replans == 0


def test_critical_distance_stops_before_obstacle():
    """FR-10: перешкода, якої немає на шляху (збоку від лінії), але прямо по курсу дрона."""
    node = FakeNode([(6.0, 0.0)])
    handler = FlyingHandler()
    node.blockage_config = BlockageConfig(lookahead=0.2)  # перевірка шляху майже вимкнена

    def spawn(n):
        if n.t >= 1.0 and n.obstacles.size == 0:
            x = n.position[0] + 0.35
            n.obstacles = wall(x, -0.1, 0.1)

    run(node, handler, 1.3, on_tick=spawn)
    assert handler.stats.critical_stops == 1
    assert handler.blocked_since is not None
    assert node.commands[-1] == (0.0, 0.0)


def test_lost_lidar_lands():
    node = FakeNode([(5.0, 0.0)])
    handler = FlyingHandler()
    run(node, handler, 1.0)
    node.scan_age = lambda: 3.0
    run(node, handler, 1.0)
    assert node.state == FlightState.LANDING
    assert 'LiDAR' in node.abort_reason
