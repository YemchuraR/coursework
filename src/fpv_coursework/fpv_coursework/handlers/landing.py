"""Посадка (FR-11) і завершення місії: успіх або Mission aborted з причиною."""
from ..flight_state import FlightState


class LandingHandler:
    def handle(self, node):
        if not node.request_in_progress:
            node.switch_mode(node.LAND_MODE, 'LAND', FlightState.WAITING_FOR_LANDING)


class WaitingForLandingHandler:
    def handle(self, node):
        if node.status is None or node.status.flying:
            return
        node.get_logger().info(f'Landing completed, altitude above start '
                               f'{node.relative_altitude() or 0.0:.2f} m')
        node.recorder.mark('landed', node.now_sec())
        if node.abort_reason:
            node.get_logger().error(f'Mission aborted: {node.abort_reason}')
            node.write_results('aborted', node.abort_reason)
        else:
            node.get_logger().info('Mission completed successfully')
            node.write_results('success')
        node.state = FlightState.FINISHED
