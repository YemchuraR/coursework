"""Обробники станів (база - лабораторна №2); сервіси ArduPilot - через node.request."""
from enum import Enum, auto

from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from std_srvs.srv import Trigger

from .flying import FlyingHandler

GUIDED, LAND = 4, 9   # номери режимів ArduCopter


class FlightState(Enum):
    WAITING_FOR_SYSTEM = auto()
    PREARM_CHECK = auto()
    SETTING_GUIDED = auto()
    ARMING = auto()
    TAKING_OFF = auto()
    HOVERING = auto()
    FLYING = auto()
    LANDING = auto()
    WAITING_FOR_LANDING = auto()
    FINISHED = auto()
    ERROR = auto()


def waiting_for_system(node):
    if node.status is not None and node.odometry is not None and node.services_ready():
        node.get_logger().info('ArduPilot, services and odometry are available')
        node.state = FlightState.PREARM_CHECK


def prearm_check(node):
    """Pre-arm з повтором кожні prearm_retry_period с до prearm_timeout (EKF ще не готовий)."""
    if node.prearm_started_at is None:
        node.prearm_started_at = node.now()
    if node.now() < node.next_prearm_at:
        return

    def not_ready(response):
        if node.now() - node.prearm_started_at >= node.prearm_timeout:
            node.fail(f'Vehicle is not armable after {node.prearm_timeout:.0f} s: '
                      f'{response.message}')
            return
        node.get_logger().warning(f'Vehicle is not armable yet: {response.message}; '
                                  f'retry in {node.prearm_retry_period:.0f} s')
        node.next_prearm_at = node.now() + node.prearm_retry_period

    node.request(node.ap_clients['prearm'], Trigger.Request(), 'pre-arm check',
                 lambda r: r.success, FlightState.SETTING_GUIDED, not_ready)


def setting_guided(node):
    node.request(node.ap_clients['mode'], ModeSwitch.Request(mode=GUIDED), 'GUIDED mode',
                 lambda r: r.status and r.curr_mode == GUIDED, FlightState.ARMING)


def arming(node):
    node.request(node.ap_clients['arm'], ArmMotors.Request(arm=True), 'motor arming',
                 lambda r: r.result, FlightState.TAKING_OFF)


def taking_off(node):
    if node.request_in_progress:
        return
    node.ground_z = node.odometry.pose.pose.position.z  # висота рахується від точки старту
    node.route_start = node.position()                  # фактичний старт (x0; y0) маршруту
    node.takeoff_status = node.status                   # далі armed перевіряється за новішим
    node.mission.mark('takeoff_start', node.now())
    node.request(node.ap_clients['takeoff'], Takeoff.Request(alt=float(node.takeoff_altitude)),
                 f'takeoff to {node.takeoff_altitude:.1f} m', lambda r: r.status,
                 FlightState.HOVERING)


def hovering(node):
    """Набір висоти: altitude_hold_time с у допуску -> FLYING; тайм-аут зльоту -> посадка."""
    now = node.now()
    elapsed = now - node.mission.data['times']['takeoff_start']
    if elapsed > node.takeoff_timeout:
        node.abort(f'takeoff timeout ({node.takeoff_timeout:.0f} s), altitude not reached')
        return
    altitude = node.odometry.pose.pose.position.z - node.ground_z
    node.get_logger().info(f'Altitude: {altitude:.2f} / {node.takeoff_altitude:.2f} m',
                           throttle_duration_sec=1.0)
    if abs(altitude - node.takeoff_altitude) > node.altitude_tolerance:
        node.altitude_ok_since = None
    elif node.altitude_ok_since is None:
        node.altitude_ok_since = now
    elif now - node.altitude_ok_since >= node.altitude_hold_time:
        node.get_logger().info(f'Target altitude reached: {altitude:.2f} m in {elapsed:.1f} s')
        node.state = FlightState.FLYING


def landing(node):
    node.request(node.ap_clients['mode'], ModeSwitch.Request(mode=LAND), 'LAND mode',
                 lambda r: r.status and r.curr_mode == LAND, FlightState.WAITING_FOR_LANDING)


def waiting_for_landing(node):
    """Посадка завершена (FR-11): успіх або Mission aborted з причиною (FR-12, FR-13)."""
    if node.status is None or node.status.flying:
        return
    node.mission.mark('landed', node.now())
    if node.abort_reason:
        node.get_logger().error(f'Mission aborted: {node.abort_reason}')
        node.write_results('aborted', node.abort_reason)
    else:
        node.get_logger().info('Mission completed successfully')
        node.write_results('success')
    node.state = FlightState.FINISHED


def make_handlers():
    route = FlyingHandler()

    def flying(node):
        if route.handle(node):     # після останньої точки - посадка (FR-11)
            node.state = FlightState.LANDING

    return {
        FlightState.WAITING_FOR_SYSTEM: waiting_for_system,
        FlightState.PREARM_CHECK: prearm_check,
        FlightState.SETTING_GUIDED: setting_guided,
        FlightState.ARMING: arming,
        FlightState.TAKING_OFF: taking_off,
        FlightState.HOVERING: hovering,
        FlightState.FLYING: flying,
        FlightState.LANDING: landing,
        FlightState.WAITING_FOR_LANDING: waiting_for_landing,
    }
