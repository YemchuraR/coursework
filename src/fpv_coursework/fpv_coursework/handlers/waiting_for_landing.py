from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class WaitingForLandingHandler(FlightStateHandler):
    def handle(self, node: "FlightTestNode") -> None:
        if node.status is None:
            return

        if not node.status.flying:
            node.get_logger().info("Landing completed")
            altitude = node.relative_altitude()
            if altitude is not None:
                node.get_logger().info(
                    f"Final altitude above start point: {altitude:.2f} m"
                )
            node.state = FlightState.FINISHED
            node.recorder.mark('landed', node.now_sec())
            if node.abort_reason:
                node.get_logger().error(f"Mission aborted: {node.abort_reason}")
                node.write_results('aborted', node.abort_reason)
            else:
                node.get_logger().info("Mission completed successfully")
                node.write_results('success')
