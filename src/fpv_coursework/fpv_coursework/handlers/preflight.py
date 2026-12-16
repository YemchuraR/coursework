"""Стани до зльоту: очікування системи, pre-arm (з повторами), GUIDED, озброєння, зліт."""
from ardupilot_msgs.srv import ArmMotors, Takeoff
from std_srvs.srv import Trigger

from ..flight_state import FlightState


class WaitingForSystemHandler:
    def handle(self, node):
        if node.status is not None and node.odometry is not None and node.services_ready():
            node.get_logger().info('ArduPilot, services and odometry are available')
            node.state = FlightState.PREARM_CHECK


class PrearmCheckHandler:
    """Pre-arm з повтором кожні prearm_retry_period с до prearm_timeout (EKF ще не готовий)."""

    def __init__(self):
        self.started_at = None
        self.next_attempt_at = 0.0

    def handle(self, node):
        now = node.now_sec()
        if self.started_at is None:
            self.started_at = now
        if not node.request_in_progress and now >= self.next_attempt_at:
            node.call_service(node.prearm_client, Trigger.Request(), 'pre-arm check',
                              lambda response: self.on_response(node, response))

    def on_response(self, node, response):
        if response.success:
            node.get_logger().info(f'Pre-arm check passed: {response.message}')
            node.state = FlightState.SETTING_GUIDED
            return
        now = node.now_sec()
        elapsed = now - self.started_at
        if elapsed >= node.prearm_timeout:
            node.fail(f'Vehicle is not armable after {elapsed:.0f} s: {response.message}')
            return
        node.get_logger().warning(f'Vehicle is not armable yet: {response.message}; '
                                  f'retry in {node.prearm_retry_period:.0f} s')
        self.next_attempt_at = now + node.prearm_retry_period


class SettingGuidedHandler:
    def handle(self, node):
        if not node.request_in_progress:
            node.switch_mode(node.GUIDED_MODE, 'GUIDED', FlightState.ARMING)


class ArmingHandler:
    def handle(self, node):
        if not node.request_in_progress:
            node.call_service(node.arm_client, ArmMotors.Request(arm=True), 'motor arming',
                              lambda response: self.on_response(node, response))

    def on_response(self, node, response):
        if not response.result:
            node.fail('ArduPilot rejected the arming request')
            return
        node.get_logger().info('Motors armed')
        node.state = FlightState.TAKING_OFF


class TakingOffHandler:
    def handle(self, node):
        if node.request_in_progress:
            return
        node.ground_z = node.odometry.pose.pose.position.z
        node.route_start = node.map_position()   # фактичний старт (x0; y0) для маршруту
        node.recorder.mark('takeoff_start', node.now_sec())
        node.call_service(node.takeoff_client, Takeoff.Request(alt=float(node.takeoff_altitude)),
                          f'takeoff to {node.takeoff_altitude:.1f} m',
                          lambda response: self.on_response(node, response))

    def on_response(self, node, response):
        if not response.status:
            node.fail('ArduPilot rejected the takeoff request')
            return
        node.get_logger().info('Takeoff command accepted, waiting for target altitude')
        node.takeoff_started_at = node.now_sec()
        node.state = FlightState.HOVERING
