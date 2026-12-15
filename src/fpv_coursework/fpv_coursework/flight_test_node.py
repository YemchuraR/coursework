from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped, TwistStamped
import math

from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .flight_state import FlightState
from .follower.path_follower import FollowerConfig
from .handlers import HANDLERS
from .mission.recorder import MissionRecorder
from .obstacles.blockage import BlockageConfig, scan_to_points
from .ros_params import declare_map_planner, declare_route

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class FlightTestNode(Node):
    GUIDED_MODE = 4
    LAND_MODE = 9

    def __init__(self):
        super().__init__("flight_test")
        self.state = FlightState.WAITING_FOR_SYSTEM
        self.request_in_progress = False
        self.status = None
        self.odometry = None
        # Висота точки старту за одометрією: висота польоту рахується від неї
        self.ground_z = None
        self.takeoff_started_at = None
        self._handlers = HANDLERS

        # Параметри задаються в config/mission_params.yaml (NFR-2)
        self.takeoff_altitude = self.declare_parameter(
            "takeoff_altitude", 2.0).value
        self.altitude_tolerance = self.declare_parameter(
            "altitude_tolerance", 0.15).value
        self.altitude_hold_time = self.declare_parameter(
            "altitude_hold_time", 2.0).value
        self.takeoff_timeout = self.declare_parameter(
            "takeoff_timeout", 30.0).value
        # Pre-arm одразу після старту SITL часто не проходить (EKF не готовий)
        self.prearm_retry_period = self.declare_parameter(
            "prearm_retry_period", 3.0).value
        self.prearm_timeout = self.declare_parameter(
            "prearm_timeout", 120.0).value

        self.status_subscription = self.create_subscription(
            Status,
            "/ap/v1/status",
            self.status_callback,
            10,
        )
        self.odometry_subscription = self.create_subscription(
            Odometry,
            "/odometry",
            self.odometry_callback,
            10,
        )
        self.prearm_client = self.create_client(
            Trigger,
            "/ap/v1/prearm_check",
        )
        self.mode_client = self.create_client(
            ModeSwitch,
            "/ap/v1/mode_switch",
        )
        self.arm_client = self.create_client(
            ArmMotors,
            "/ap/v1/arm_motors",
        )
        self.takeoff_client = self.create_client(
            Takeoff,
            "/ap/v1/experimental/takeoff",
        )
        # Місія (етап 8): маршрут, планування, виконання шляху
        p = self.declare_parameter
        self.control_period = p('control_period', 0.1).value
        self.map_frame = p('map_frame', 'map').value
        self.base_frame = p('base_frame', 'base_link').value
        self.waypoint_hold_time = p('waypoint_hold_time', 1.0).value
        self.replan_period = p('replan_period', 2.0).value
        self.no_path_timeout = p('no_path_timeout', 10.0).value
        self.position_timeout = p('position_timeout', 2.0).value
        self.follower_config = FollowerConfig(
            max_speed=p('max_speed', 0.7).value,
            speed_gain=p('speed_gain', 0.8).value,
            goal_tolerance=p('waypoint_tolerance', 0.2).value,
            vertex_tolerance=p('vertex_tolerance', 0.3).value,
            corner_speed=p('corner_speed', 0.3).value,
            corner_radius=p('corner_radius', 0.5).value,
        )
        self.route = declare_route(self)
        self.map_planner = declare_map_planner(self)

        # Реакція на перешкоди (етап 9: п. 8.4, FR-9, FR-10)
        self.blockage_config = BlockageConfig(
            blocking_distance=p('blocking_distance', 0.30).value,
            lookahead=p('blockage_lookahead', 5.0).value,
            min_points=p('blockage_min_points', 3).value,
            critical_distance=p('critical_distance', 0.40).value,
            critical_half_angle=math.radians(p('critical_half_angle_deg', 30.0).value),
        )
        self.blocked_wait_time = p('blocked_wait_time', 1.0).value
        self.blocked_timeout = p('blocked_timeout', 15.0).value
        self.scan_timeout = p('scan_timeout', 2.0).value
        self.use_lidar_in_planning = p('use_lidar_in_planning', True).value
        self.scan = None
        self.scan_received_at = None
        self._scan_cache = None   # (scan, points, pose)
        self._map_cache = None    # (map, points)

        # Запис результатів польоту для експериментів ('' - не зберігати)
        self.results_file = p('results_file', '').value
        self.recorder = MissionRecorder({
            'route': self.route.name,
            'planner': self.map_planner.planner.name,
            'smoothing': self.map_planner.config.smoothing,
            'safety_margin': self.map_planner.config.safety_margin,
            'unknown_cost': self.map_planner.config.unknown_cost,
            'max_speed': self.follower_config.max_speed,
            'waypoint_tolerance': self.follower_config.goal_tolerance,
            'replan_period': self.replan_period,
        })

        self.route_start = None
        # Причина аварійного завершення (None - місія виконана); див. abort()
        self.abort_reason = None
        self.map_msg = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, LATCHED)
        self.create_subscription(LaserScan, p('scan_topic', '/scan').value,
                                 self.scan_callback, qos_profile_sensor_data)
        self.cmd_vel_publisher = self.create_publisher(TwistStamped, '/ap/v1/cmd_vel', 10)
        self.path_publisher = self.create_publisher(Path, '/planned_path', LATCHED)

        self.timer = self.create_timer(self.control_period, self.control_loop)
        self.get_logger().info("Flight test node started")
        self.get_logger().info(
            f"Takeoff altitude {self.takeoff_altitude:.2f} m "
            f"(+/- {self.altitude_tolerance:.2f} m), "
            f"timeout {self.takeoff_timeout:.0f} s"
        )
        self.get_logger().info("Waiting for ArduPilot and ROS services...")

    def status_callback(self, message):
        self.status = message

    def odometry_callback(self, message):
        self.odometry = message

    def map_callback(self, message):
        self.map_msg = message

    def scan_callback(self, message):
        self.scan = message
        self.scan_received_at = self.now_sec()

    def scan_age(self):
        """Скільки секунд немає нового скану (inf - ще не було)."""
        if self.scan_received_at is None:
            return math.inf
        return self.now_sec() - self.scan_received_at

    def lidar_obstacles(self):
        """
        Точки поточного скану в кадрі карти і поза сканера (x, y, yaw).

        None, якщо скану або TF ще немає. Кешується до наступного скану.
        """
        scan = self.scan
        if scan is None:
            return None
        if self._scan_cache is not None and self._scan_cache[0] is scan:
            return self._scan_cache[1], self._scan_cache[2]
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, scan.header.frame_id, Time())
        except TransformException as error:
            self.get_logger().warning(
                f'No transform {self.map_frame} -> {scan.header.frame_id}: {error}',
                throttle_duration_sec=5.0)
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        pose = (t.transform.translation.x, t.transform.translation.y, yaw)
        points = scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment,
                                scan.range_min, scan.range_max, pose)
        self._scan_cache = (scan, points, pose)
        return points, pose

    def map_obstacles(self):
        """Центри зайнятих клітинок поточної карти (кешується до нової карти)."""
        if self.map_msg is None:
            return np.empty((0, 2))
        if self._map_cache is None or self._map_cache[0] is not self.map_msg:
            self._map_cache = (self.map_msg, self.map_planner.occupied_points(self.map_msg))
        return self._map_cache[1]

    def map_position(self):
        """Позиція (x, y) у кадрі карти або None, якщо TF ще немає."""
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException as error:
            self.get_logger().warning(
                f'No transform {self.map_frame} -> {self.base_frame}: {error}',
                throttle_duration_sec=5.0)
            return None
        return t.transform.translation.x, t.transform.translation.y

    def send_velocity(self, vx, vy):
        """Горизонтальна швидкість у кадрі карти (ENU), вертикальна = 0."""
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.map_frame
        message.twist.linear.x = float(vx)
        message.twist.linear.y = float(vy)
        self.cmd_vel_publisher.publish(message)

    def publish_path(self, points):
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_publisher.publish(path)

    def now_sec(self):
        """Поточний час вузла, с (час симуляції при use_sim_time)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def relative_altitude(self):
        """Висота над точкою старту, м (None, якщо даних ще немає)."""
        if self.odometry is None or self.ground_z is None:
            return None
        return self.odometry.pose.pose.position.z - self.ground_z

    def services_ready(self):
        return (
            self.prearm_client.service_is_ready()
            and self.mode_client.service_is_ready()
            and self.arm_client.service_is_ready()
            and self.takeoff_client.service_is_ready()
        )

    def control_loop(self):
        handler = self._handlers.get(self.state)
        if handler is not None:
            handler.handle(self)

    def call_mode_switch(self, mode, callback):
        self.request_in_progress = True
        request = ModeSwitch.Request()
        request.mode = mode
        future = self.mode_client.call_async(request)
        future.add_done_callback(callback)
        self.get_logger().info(f"Requesting flight mode {mode}")

    def abort(self, reason):
        """Безпечне завершення місії: посадка з фіксацією причини (FR-12)."""
        self.get_logger().error(f"Aborting mission: {reason}; landing")
        self.abort_reason = reason
        self.state = FlightState.LANDING

    def write_results(self, status, reason=''):
        """Зберігає запис польоту в results_file (якщо задано)."""
        self.recorder.mark('end', self.now_sec())
        self.recorder.finish(status, reason, self.recorder.obstacles or None)
        if not self.results_file:
            return
        try:
            self.recorder.save(self.results_file)
            self.get_logger().info(f"Results saved to {self.results_file}")
        except OSError as error:
            self.get_logger().error(f"Cannot save results to {self.results_file}: {error}")

    def fail(self, message):
        self.get_logger().error(message)
        self.write_results('error', message)
        self.state = FlightState.ERROR
