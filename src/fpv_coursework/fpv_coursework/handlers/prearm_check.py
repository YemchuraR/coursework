from functools import partial
from typing import TYPE_CHECKING

from std_srvs.srv import Trigger

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class PrearmCheckHandler(FlightStateHandler):
    """Pre-arm з повторами кожні prearm_retry_period с до prearm_timeout."""

    def __init__(self):
        self.started_at = None
        self.next_attempt_at = 0.0
        self.attempts = 0

    def handle(self, node: "FlightTestNode") -> None:
        now = node.now_sec()
        if self.started_at is None:
            self.started_at = now
        if not node.request_in_progress and now >= self.next_attempt_at:
            self.call_prearm_check(node)

    def call_prearm_check(self, node: "FlightTestNode") -> None:
        node.request_in_progress = True
        self.attempts += 1
        request = Trigger.Request()
        future = node.prearm_client.call_async(request)
        future.add_done_callback(partial(self.prearm_callback, node))
        node.get_logger().info(f"Running pre-arm check (attempt {self.attempts})")

    def prearm_callback(self, node: "FlightTestNode", future) -> None:
        node.request_in_progress = False
        try:
            response = future.result()
        except Exception as error:
            node.fail(f"Pre-arm service failed: {error}")
            return

        if not response.success:
            now = node.now_sec()
            elapsed = now - self.started_at
            if elapsed >= node.prearm_timeout:
                node.fail(f"Vehicle is not armable after {elapsed:.0f} s "
                          f"({self.attempts} attempts): {response.message}")
                return
            node.get_logger().warning(
                f"Vehicle is not armable yet: {response.message}; "
                f"retry in {node.prearm_retry_period:.0f} s "
                f"({elapsed:.0f}/{node.prearm_timeout:.0f} s)")
            self.next_attempt_at = now + node.prearm_retry_period
            return

        node.get_logger().info(f"Pre-arm check passed: {response.message}")
        node.state = FlightState.SETTING_GUIDED
