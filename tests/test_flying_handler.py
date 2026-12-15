"""Тести стану FLYING з фіктивним вузлом (без ROS): точки, посадка, FR-12."""
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')  # handlers імпортують модулі вузла

from fpv_coursework.flight_state import FlightState  # noqa: E402
from fpv_coursework.follower.path_follower import FollowerConfig  # noqa: E402
from fpv_coursework.handlers.flying import FlyingHandler  # noqa: E402


class FakeLogger:
    def __getattr__(self, name):
        return lambda *a, **k: None


class FakePlanner:
    def __init__(self, ok=True):
        self.ok = ok
        self.calls = 0

    def plan_on_map(self, map_msg, start, goal):
        self.calls += 1
        metrics = SimpleNamespace(path_length_m=1.0, turns=0, expanded_cells=1,
                                  planning_time_ms=1.0)
        return SimpleNamespace(ok=self.ok, message='blocked', points=[start, goal],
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


def run(node, handler, seconds, dt=0.1):
    for _ in range(int(seconds / dt)):
        if node.state != FlightState.FLYING:
            break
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
