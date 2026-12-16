"""Pre-arm: повтор спроб до тайм-ауту (EKF після старту SITL ще не готовий)."""
from types import SimpleNamespace

import pytest

pytest.importorskip('std_srvs')

from fpv_coursework.flight_state import FlightState  # noqa: E402
from fpv_coursework.handlers.preflight import PrearmCheckHandler  # noqa: E402


class FakeFuture:
    def __init__(self, success):
        self.response = SimpleNamespace(success=success, message='m')
        self.callback = None

    def add_done_callback(self, cb):
        self.callback = cb

    def result(self):
        return self.response


class FakeNode:
    def __init__(self, results):
        self.t = 0.0
        self.results = list(results)
        self.calls = 0
        self.state = FlightState.PREARM_CHECK
        self.request_in_progress = False
        self.prearm_retry_period = 3.0
        self.prearm_timeout = 20.0
        node = self

        class Client:
            def call_async(self, request):
                node.calls += 1
                future = FakeFuture(node.results.pop(0) if node.results else False)
                node.pending = future
                return future
        self.prearm_client = Client()
        self.pending = None

    def call_service(self, client, request, what, on_response):
        self.request_in_progress = True

        def done(future):
            self.request_in_progress = False
            on_response(future.result())
        client.call_async(request).add_done_callback(done)

    def now_sec(self):
        return self.t

    def get_logger(self):
        return SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None)

    def fail(self, message):
        self.state = FlightState.ERROR


def run(node, handler, seconds, dt=0.2):
    for _ in range(int(seconds / dt)):
        if node.state != FlightState.PREARM_CHECK:
            break
        handler.handle(node)
        if node.pending is not None:
            future, node.pending = node.pending, None
            future.callback(future)
        node.t += dt


def test_retries_until_armable():
    node = FakeNode([False, False, True])
    run(node, PrearmCheckHandler(), 30.0)
    assert node.state == FlightState.SETTING_GUIDED
    assert node.calls == 3
    assert node.t == pytest.approx(6.0, abs=0.3)  # дві паузи по 3 с


def test_fails_after_timeout():
    node = FakeNode([])
    run(node, PrearmCheckHandler(), 60.0)
    assert node.state == FlightState.ERROR
    assert 20.0 <= node.t <= 24.0
    assert node.calls == 8  # 0, 3, ..., 21 с
