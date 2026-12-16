"""
Вузол місії: машина станів (handlers/), дані ArduPilot, карта, LiDAR, TF.

Параметри - config/mission_params.yaml (NFR-2).
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .flight_state import FlightState
from .follower.path_follower import FollowerConfig
from .handlers import HANDLERS
from .mission.recorder import MissionRecorder
from .mission.route import load_route
from .obstacles.blockage import BlockageConfig, scan_to_points
from .planning.astar import create_planner
from .planning.planner import MapPlanner, PlanningConfig

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class FlightTestNode(Node):
    GUIDED_MODE = 4
    LAND_MODE = 9

    def __init__(self):
        super().__init__('flight_test')
        self.state = FlightState.WAITING_FOR_SYSTEM
        self.request_in_progress = False
        self.status = self.odometry = self.map_msg = self.scan = None
        self.scan_received_at = None
        self.ground_z = None        # висота точки старту: висота польоту рахується від неї
        self.route_start = None     # фактичний старт (x0; y0) у кадрі карти
        self.abort_reason = None    # причина аварійного завершення (None - успіх)
        self._scan_cache = self._map_cache = None
        self.declare_all_parameters()

        self.create_subscription(Status, '/ap/v1/status', self.on_status, 10)
        self.create_subscription(Odometry, '/odometry', self.on_odometry, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(LaserScan, self.scan_topic, self.on_scan,
                                 qos_profile_sensor_data)
        self.prearm_client = self.create_client(Trigger, '/ap/v1/prearm_check')
        self.mode_client = self.create_client(ModeSwitch, '/ap/v1/mode_switch')
        self.arm_client = self.create_client(ArmMotors, '/ap/v1/arm_motors')
        self.takeoff_client = self.create_client(Takeoff, '/ap/v1/experimental/takeoff')
        self.cmd_vel_publisher = self.create_publisher(TwistStamped, '/ap/v1/cmd_vel', 10)
        self.path_publisher = self.create_publisher(Path, '/planned_path', LATCHED)
        self.marker_publisher = self.create_publisher(MarkerArray, '/route_markers', LATCHED)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(self.control_period, self.control_loop)
        self.get_logger().info('Waiting for ArduPilot and ROS services...')

    def declare_all_parameters(self):
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.takeoff_altitude = p('takeoff_altitude', 2.0)
        self.altitude_tolerance = p('altitude_tolerance', 0.15)
        self.altitude_hold_time = p('altitude_hold_time', 2.0)
        self.takeoff_timeout = p('takeoff_timeout', 30.0)
        # Pre-arm одразу після старту SITL часто не проходить (EKF не готовий)
        self.prearm_retry_period = p('prearm_retry_period', 3.0)
        self.prearm_timeout = p('prearm_timeout', 120.0)
        self.control_period = p('control_period', 0.1)
        self.map_frame = p('map_frame', 'map')
        self.base_frame = p('base_frame', 'base_link')
        self.waypoint_hold_time = p('waypoint_hold_time', 1.0)
        self.replan_period = p('replan_period', 2.0)
        self.no_path_timeout = p('no_path_timeout', 10.0)
        self.position_timeout = p('position_timeout', 2.0)
        self.follower_config = FollowerConfig(
            p('max_speed', 0.7), p('speed_gain', 0.8), p('waypoint_tolerance', 0.2),
            p('vertex_tolerance', 0.3), p('corner_speed', 0.3), p('corner_radius', 0.5))
        # Реакція на перешкоди (п. 8.4, FR-9, FR-10)
        self.blockage_config = BlockageConfig(
            p('blocking_distance', 0.30), p('blockage_lookahead', 5.0),
            p('blockage_min_points', 3), p('critical_distance', 0.40),
            math.radians(p('critical_half_angle_deg', 30.0)))
        self.blocked_wait_time = p('blocked_wait_time', 1.0)
        self.blocked_timeout = p('blocked_timeout', 15.0)
        self.scan_timeout = p('scan_timeout', 2.0)
        self.scan_topic = p('scan_topic', '/scan')
        self.use_lidar_in_planning = p('use_lidar_in_planning', True)
        # Маршрут і планувальник (NFR-8: алгоритм вибирається в YAML)
        default_route = os.path.join(get_package_share_directory('fpv_coursework'),
                                     'config', 'route_r03.yaml')
        self.route = load_route(p('route_file', default_route))
        planner = create_planner(p('planner.algorithm', 'astar'), p('planner.neighbors', 4),
                                 p('planner.heuristic', 'manhattan'),
                                 p('planner.heuristic_weight', 1.0))
        config = PlanningConfig(p('safety_margin', 0.5), p('unknown_cost', 3.0),
                                p('occupied_threshold', 65), p('smoothing', 'until_stable'),
                                p('map_padding', 1.0))
        self.map_planner = MapPlanner(planner, config)
        self.get_logger().info(
            f'Route {self.route.name} ({len(self.route)} waypoints), planner {planner.name}, '
            f'safety margin {config.safety_margin:.2f} m, smoothing {config.smoothing}')
        # Запис польоту для експериментів ('' - не зберігати)
        self.results_file = p('results_file', '')
        self.recorder = MissionRecorder({
            'route': self.route.name, 'planner': planner.name, 'smoothing': config.smoothing,
            'safety_margin': config.safety_margin, 'max_speed': self.follower_config.max_speed,
            'waypoint_tolerance': self.follower_config.goal_tolerance})

    def control_loop(self):
        """Такт машини станів: обробник поточного стану (FINISHED/ERROR - немає)."""
        handler = HANDLERS.get(self.state)
        if handler is not None:
            handler.handle(self)

    # --- вхідні дані ---

    def on_status(self, message):
        self.status = message

    def on_odometry(self, message):
        self.odometry = message

    def on_map(self, message):
        self.map_msg = message

    def on_scan(self, message):
        self.scan = message
        self.scan_received_at = self.now_sec()

    def now_sec(self):
        """Час вузла, с (час симуляції)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def scan_age(self):
        if self.scan_received_at is None:
            return math.inf
        return self.now_sec() - self.scan_received_at

    def services_ready(self):
        return all(c.service_is_ready() for c in (
            self.prearm_client, self.mode_client, self.arm_client, self.takeoff_client))

    def relative_altitude(self):
        """Висота над точкою старту, м (None - даних ще немає)."""
        if self.odometry is None or self.ground_z is None:
            return None
        return self.odometry.pose.pose.position.z - self.ground_z

    def lookup(self, frame):
        """Поза (x, y, yaw) кадру frame у кадрі карти або None."""
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, frame, Time())
        except TransformException as error:
            self.get_logger().warning(f'No transform {self.map_frame} -> {frame}: {error}',
                                      throttle_duration_sec=5.0)
            return None
        q, p = t.transform.rotation, t.transform.translation
        return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

    def map_position(self):
        pose = self.lookup(self.base_frame)
        return None if pose is None else pose[:2]

    def lidar_points(self):
        """(точки поточного скану в кадрі карти, поза сканера) або None; кеш до нового скану."""
        scan = self.scan
        if scan is None:
            return None
        if self._scan_cache is None or self._scan_cache[0] is not scan:
            pose = self.lookup(scan.header.frame_id)
            if pose is None:
                return None
            self._scan_cache = (scan, (scan_to_points(scan, pose), pose))
        return self._scan_cache[1]

    def map_obstacles(self):
        """Центри зайнятих клітинок карти SLAM (кеш до нової карти)."""
        if self.map_msg is None:
            return np.empty((0, 2))
        if self._map_cache is None or self._map_cache[0] is not self.map_msg:
            self._map_cache = (self.map_msg, self.map_planner.occupied_points(self.map_msg))
        return self._map_cache[1]

    # --- вихідні дані ---

    def send_velocity(self, vx, vy):
        """Горизонтальна швидкість у кадрі карти (перевірено польотом), vz = 0."""
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.map_frame
        message.twist.linear.x, message.twist.linear.y = float(vx), float(vy)
        self.cmd_vel_publisher.publish(message)

    def publish_path(self, points):
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped(header=path.header)
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            path.poses.append(pose)
        self.path_publisher.publish(path)

    def publish_markers(self, start, waypoints):
        """RViz: старт S (куб) і точки P1..Pn (сфери діаметром 2 x допуск) з підписами."""
        markers = MarkerArray()
        size = 2.0 * self.follower_config.goal_tolerance
        points = [('S', start)] + [(f'P{i}', wp) for i, wp in enumerate(waypoints, 1)]
        for i, (label, (x, y)) in enumerate(points):
            for ns, kind, z in (('waypoints', Marker.CUBE if label == 'S' else Marker.SPHERE, 0.0),
                                ('labels', Marker.TEXT_VIEW_FACING, 0.5)):
                m = Marker(ns=ns, id=i, type=kind, text=label if ns == 'labels' else '')
                m.header.frame_id = self.map_frame
                m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), z
                m.scale.x = m.scale.y = m.scale.z = size if ns == 'waypoints' else 0.4
                m.color.r, m.color.g, m.color.b, m.color.a = (
                    (1.0, 1.0, 1.0, 1.0) if ns == 'labels' else
                    (0.0, 0.8, 0.0, 0.8) if label == 'S' else (0.0, 0.4, 1.0, 0.8))
                markers.markers.append(m)
        self.marker_publisher.publish(markers)

    # --- виклики сервісів і завершення ---

    def call_service(self, client, request, what, on_response):
        """Асинхронний виклик; помилка виклику -> ERROR, відповідь -> on_response."""
        self.request_in_progress = True
        self.get_logger().info(f'Requesting {what}')

        def done(future):
            self.request_in_progress = False
            try:
                response = future.result()
            except Exception as error:
                self.fail(f'{what} request failed: {error}')
                return
            on_response(response)

        client.call_async(request).add_done_callback(done)

    def switch_mode(self, mode, name, next_state):
        def on_response(response):
            if not response.status or response.curr_mode != mode:
                self.fail(f'Could not enable {name} mode, current mode: {response.curr_mode}')
                return
            self.get_logger().info(f'{name} mode enabled')
            self.state = next_state

        self.call_service(self.mode_client, ModeSwitch.Request(mode=mode),
                          f'{name} mode', on_response)

    def abort(self, reason):
        """Безпечне завершення: посадка з фіксацією причини (FR-12)."""
        self.get_logger().error(f'Aborting mission: {reason}; landing')
        self.abort_reason = reason
        self.state = FlightState.LANDING

    def write_results(self, status, reason=''):
        self.recorder.mark('end', self.now_sec())
        if not self.results_file:
            return
        try:
            self.recorder.save(self.results_file, status, reason)
            self.get_logger().info(f'Results saved to {self.results_file}')
        except OSError as error:
            self.get_logger().error(f'Cannot save results to {self.results_file}: {error}')

    def fail(self, message):
        self.get_logger().error(message)
        self.write_results('error', message)
        self.state = FlightState.ERROR
