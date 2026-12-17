"""Вузол і стани на rclpy без симулятора: фіктивні час, поза, сервіси, LiDAR (п. 8.4, 8.5)."""
import json
from types import SimpleNamespace as NS

import numpy as np
import pytest

from conftest import CONFIG, map_msg, scan

rclpy = pytest.importorskip('rclpy')
from fpv_coursework.handlers import FlightState as S  # noqa: E402
from fpv_coursework.flight_test_node import FlightTestNode  # noqa: E402

FREE = map_msg(['.' * 120] * 60, 0.1, (-10.0, -3.0))      # x -10..2, y -3..3
WALL = map_msg(['.' * 80 + '#' + '.' * 39] * 60, 0.1, (-10.0, -3.0))  # стіна x = -1.95


class Client:
    """Сервіс ArduPilot: answer(запит, номер виклику) -> відповідь або виняток."""

    def __init__(self, answer):
        self.answer, self.calls = answer, 0

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.calls += 1
        self.response = self.answer(request, self.calls)
        return self

    def add_done_callback(self, done):   # відповідь приходить одразу
        done(self)

    def result(self):
        if isinstance(self.response, Exception):
            raise self.response
        return self.response


@pytest.fixture
def node():
    rclpy.init(args=['--ros-args', '--params-file', CONFIG + 'mission_params.yaml'])
    n = FlightTestNode()
    n.t, n.pos, n.obstacles, n.commands = 0.0, [0.0, 0.0], np.empty((0, 2)), []
    n.now = lambda: n.t
    n.lookup = lambda frame: (n.pos[0], n.pos[1], 0.0)
    n.cmd_vel_publisher = NS(publish=n.commands.append)
    n.on_map(FREE)
    n.status = NS(armed=True, flying=True)
    n.ap_clients['prearm'] = Client(lambda r, i: NS(success=i > 1, message=f'try {i}'))
    n.ap_clients['mode'] = Client(lambda r, i: NS(status=True, curr_mode=r.mode))
    n.ap_clients['arm'] = Client(lambda r, i: NS(result=True))
    n.ap_clients['takeoff'] = Client(lambda r, i: NS(status=True))
    yield n
    n.destroy_node()
    rclpy.shutdown()


def run(n, seconds, until=lambda n: False, lidar=True, altitude=2.0):
    for _ in range(int(seconds * 10)):
        if until(n) or n.state in (S.FINISHED, S.ERROR):
            return
        n.odometry = NS(pose=NS(pose=NS(position=NS(z=altitude * (n.ground_z is not None)))))
        if lidar:
            n.on_scan(scan(np.array(n.pos), n.obstacles))
        if n.state == S.WAITING_FOR_LANDING:
            n.status = NS(armed=False, flying=False)
        n.control_loop()
        if n.state == S.FLYING and n.commands:
            v = n.commands[-1].twist.linear
            n.pos = [n.pos[0] + 0.1 * v.x, n.pos[1] + 0.1 * v.y]
        n.t += 0.1


def flying(n):
    run(n, 60, until=lambda n: n.state == S.FLYING)
    assert n.state == S.FLYING


def test_full_mission_with_prearm_retry(node, tmp_path):
    node.results_file = str(tmp_path / 'run.json')
    run(node, 200)
    assert node.state == S.FINISHED and node.abort_reason is None
    assert node.ap_clients['prearm'].calls == 2 and node.mission.finished
    data = json.loads((tmp_path / 'run.json').read_text())
    assert data['status'] == 'success' and len(data['segments']) == 5
    assert max(s['error_m'] for s in data['segments'].values()) <= 0.2
    assert max(np.hypot(c.twist.linear.x, c.twist.linear.y) for c in node.commands) <= 0.7001


def test_new_obstacle_stop_replan_continue(node):
    flying(node)
    run(node, 30, until=lambda n: n.pos[0] < -0.8)
    goal = np.array(node.mission.goal)
    centre = np.array(node.pos) + 1.2 * (goal - node.pos) / np.linalg.norm(goal - node.pos)
    angles = np.linspace(0, 2 * np.pi, 40)
    node.obstacles = centre + 0.3 * np.column_stack((np.cos(angles), np.sin(angles)))
    run(node, 60, until=lambda n: n.mission.index == 1)
    data = node.mission.data
    assert node.mission.index == 1 and data['blockages'] >= 1 and data['stop_durations']


def test_critical_distance_stops(node):
    flying(node)
    run(node, 30, until=lambda n: n.pos[0] < -0.5)
    direction = np.array(node.mission.goal) - node.pos
    node.obstacles = np.array([node.pos + 0.35 * direction / np.linalg.norm(direction)])
    run(node, 0.2)
    assert node.mission.data['critical_stops'] == 1 and node.commands[-1].twist.linear.x == 0


@pytest.mark.parametrize('change, reason', [
    (lambda n: n.on_map(WALL), 'after blockage'),
    (lambda n: setattr(n, 'map_msg', None), 'no path to P1 for 10 s'),
    (lambda n: setattr(n, 'lookup', lambda frame: None), 'no position'),
    (lambda n: setattr(n, 'segment_timeout', 1.0), 'P1 not reached in time'),
    (lambda n: setattr(n, 'mission_timeout', 1.0), 'mission timeout'),
])
def test_safe_landing_with_reason(node, change, reason):
    node.blocked_timeout = 3.0
    flying(node)
    run(node, 3)
    change(node)
    run(node, 30)
    assert node.state == S.FINISHED and reason in node.abort_reason


def test_lost_lidar_and_takeoff_timeout(node):
    node.results_file = '/nonexistent/run.json'         # помилка запису лише в журнал
    flying(node)
    run(node, 5, lidar=False)
    assert node.state == S.FINISHED and 'no LiDAR' in node.abort_reason
    node.state, node.abort_reason, node.ground_z = S.TAKING_OFF, None, None
    node.mission.data['times'].clear()
    run(node, 40, altitude=0.5)
    assert 'takeoff timeout' in node.abort_reason


@pytest.mark.parametrize('client, answer, message', [
    ('prearm', lambda r, i: NS(success=False, message='EKF'), 'not armable after'),
    ('arm', lambda r, i: NS(result=False), 'motor arming rejected'),
    ('takeoff', lambda r, i: RuntimeError('timeout'), 'request failed: timeout'),
])
def test_service_errors(node, client, answer, message, tmp_path):
    node.prearm_timeout, node.results_file = 5.0, str(tmp_path / 'run.json')
    node.ap_clients[client] = Client(answer)
    run(node, 30)
    data = json.loads((tmp_path / 'run.json').read_text())
    assert node.state == S.ERROR and data['status'] == 'error' and message in data['reason']


def test_unexpected_disarm_and_missing_tf(node):
    flying(node)
    node.status = NS(armed=False, flying=True)
    run(node, 1)
    assert node.state == S.ERROR
    del node.lookup                                     # справжній TF-буфер, перетворень немає
    node.on_scan(scan(np.zeros(2), []))
    assert node.position() is None and node.lidar is None
