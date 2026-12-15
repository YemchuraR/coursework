from typing import TYPE_CHECKING

from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class HoveringHandler(FlightStateHandler):
    """Чекає, поки дрон набере задану висоту і стабільно її втримає."""

    LOG_PERIOD = 1.0

    def __init__(self):
        # Повідомлення статусу, яке було актуальним на початку зависання
        self._status_at_start = None
        # Момент, з якого висота безперервно перебуває в допуску
        self._in_tolerance_since = None
        self._last_log = 0.0

    def handle(self, node: "FlightTestNode") -> None:
        if node.status is None:
            return

        if self._status_at_start is None:
            self._status_at_start = node.status

        # Перевіряємо armed лише коли прийшло СВІЖЕ повідомлення статусу:
        # старе могло бути отримане ще до озброєння (armed=False)
        status_is_fresh = node.status is not self._status_at_start
        if status_is_fresh and not node.status.armed:
            node.fail("Drone disarmed unexpectedly during takeoff")
            return

        now = node.now_sec()
        elapsed = now - node.takeoff_started_at
        if elapsed > node.takeoff_timeout:
            # Безпечне завершення: не залишаємо дрон у повітрі
            node.get_logger().error(
                f"Takeoff timeout ({node.takeoff_timeout:.0f} s): "
                f"altitude not reached, landing"
            )
            node.state = FlightState.LANDING
            return

        altitude = node.relative_altitude()
        if altitude is None:
            return

        if now - self._last_log >= self.LOG_PERIOD:
            self._last_log = now
            node.get_logger().info(
                f"Altitude: {altitude:.2f} / {node.takeoff_altitude:.2f} m"
            )

        error = abs(altitude - node.takeoff_altitude)
        if error > node.altitude_tolerance:
            self._in_tolerance_since = None
            return

        if self._in_tolerance_since is None:
            self._in_tolerance_since = now
        if now - self._in_tolerance_since < node.altitude_hold_time:
            return

        node.get_logger().info(
            f"Target altitude reached: {altitude:.2f} m "
            f"(error {error:.2f} m) in {elapsed:.1f} s"
        )
        # TODO: перехід у FLYING, коли буде path follower.
        # Поки що одразу посадка, щоб перевірити повний цикл (етап 5, Т1).
        node.get_logger().info("No path follower yet, starting landing")
        node.state = FlightState.LANDING
