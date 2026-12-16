"""Набір висоти після команди зльоту: висота в допуску altitude_hold_time с -> FLYING."""
from ..flight_state import FlightState


class HoveringHandler:
    def __init__(self):
        self.status_at_start = None    # статус, актуальний на початку (міг бути ще до arm)
        self.in_tolerance_since = None
        self.last_log_at = 0.0

    def handle(self, node):
        if node.status is None:
            return
        if self.status_at_start is None:
            self.status_at_start = node.status
        # armed перевіряємо лише за свіжим статусом
        if node.status is not self.status_at_start and not node.status.armed:
            node.fail('Drone disarmed unexpectedly during takeoff')
            return
        now = node.now_sec()
        elapsed = now - node.takeoff_started_at
        if elapsed > node.takeoff_timeout:
            node.abort(f'takeoff timeout ({node.takeoff_timeout:.0f} s), altitude not reached')
            return
        altitude = node.relative_altitude()
        if altitude is None:
            return
        if now - self.last_log_at >= 1.0:
            self.last_log_at = now
            node.get_logger().info(f'Altitude: {altitude:.2f} / {node.takeoff_altitude:.2f} m')
        if abs(altitude - node.takeoff_altitude) > node.altitude_tolerance:
            self.in_tolerance_since = None
            return
        if self.in_tolerance_since is None:
            self.in_tolerance_since = now
        if now - self.in_tolerance_since >= node.altitude_hold_time:
            node.get_logger().info(f'Target altitude reached: {altitude:.2f} m in {elapsed:.1f} s')
            node.state = FlightState.FLYING
