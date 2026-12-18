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


ANSWERS = {'prearm': lambda r, i: NS(success=i > 1, message=f'try {i}'),   # повтор pre-arm
           'mode': lambda r, i: NS(status=True, curr_mode=r.mode),
           'arm': lambda r, i: NS(result=True), 'takeoff': lambda r, i: NS(status=True)}


class Client:
    """Сервіс ArduPilot: answer(запит, номер виклику) -> відповідь або виняток, одразу."""

    def __init__(self, answer):
        self.answer, self.calls, self.service_is_ready = answer, 0, lambda: True

    def call_async(self, request):
        self.calls += 1
        self.response = self.answer(request, self.calls)
        return self

    def add_done_callback(self, done):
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
    n.now, n.lookup = lambda: n.t, lambda frame: (n.pos[0], n.pos[1], 0.0)
    n.cmd_vel_publisher = NS(publish=n.commands.append)
    n.on_map(FREE)
    n.status = NS(armed=True, flying=True)
    n.ap_clients.update({name: Client(answer) for name, answer in ANSWERS.items()})
    yield n
    n.destroy_node()
    rclpy.shutdown()


def run(n, seconds, until=lambda n: False):
    """Такти 10 Гц: висота 2 м після зльоту, скан, рух за командою швидкості."""
    for _ in range(int(seconds * 10)):
        if until(n) or n.state in (S.FINISHED, S.ERROR):
            return
        n.odometry = NS(pose=NS(pose=NS(position=NS(z=2.0 * (n.ground_z is not None)))))
        n.on_scan(scan(np.array(n.pos), n.obstacles))
        if n.state == S.WAITING_FOR_LANDING:
            n.status = NS(armed=False, flying=False)
        n.control_loop()
        if n.state == S.FLYING and n.commands:
            v = n.commands[-1].twist.linear
            n.pos = [n.pos[0] + 0.1 * v.x, n.pos[1] + 0.1 * v.y]
        n.t += 0.1


def test_full_mission_with_prearm_retry(node, tmp_path):
    node.results_file = str(tmp_path / 'run.json')
    run(node, 200)
    data = json.loads((tmp_path / 'run.json').read_text())
    assert node.state == S.FINISHED and node.ap_clients['prearm'].calls == 2
    assert data['status'] == 'success' and len(data['segments']) == 5
    assert max(s['error_m'] for s in data['segments'].values()) <= 0.2
    assert max(np.hypot(c.twist.linear.x, c.twist.linear.y) for c in node.commands) <= 0.7001


def test_new_obstacle_stop_replan_continue(node):
    run(node, 90, until=lambda n: n.pos[0] < -0.8)
    goal = np.array(node.mission.goal)
    centre = np.array(node.pos) + 1.2 * (goal - node.pos) / np.linalg.norm(goal - node.pos)
    angles = np.linspace(0, 2 * np.pi, 40)
    node.obstacles = centre + 0.3 * np.column_stack((np.cos(angles), np.sin(angles)))
    run(node, 60, until=lambda n: n.mission.index == 1)
    assert node.mission.index == 1 and node.mission.data['stop_durations']


@pytest.mark.parametrize('change, reason', [
    (lambda n: n.on_map(WALL), 'after blockage'),
    (lambda n: setattr(n, 'lookup', lambda frame: None), 'no position'),
])
def test_safe_landing_with_reason(node, change, reason):
    node.blocked_timeout = 3.0
    run(node, 60, until=lambda n: n.state == S.FLYING)
    run(node, 3)
    change(node)
    run(node, 30)
    assert node.state == S.FINISHED and reason in node.abort_reason


def test_service_failure_is_error(node, tmp_path):
    node.results_file = str(tmp_path / 'run.json')
    node.ap_clients['arm'] = Client(lambda r, i: RuntimeError('timeout'))
    run(node, 30)
    data = json.loads((tmp_path / 'run.json').read_text())
    assert node.state == S.ERROR and 'request failed: timeout' in data['reason']
