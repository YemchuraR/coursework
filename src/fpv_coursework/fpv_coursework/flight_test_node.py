"""Вузол місії (база - лабораторна №2): машина станів, ArduPilot, карта, LiDAR, TF."""
import math
import os
import signal

from ament_index_python.packages import get_package_share_directory
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .grid import occupied_points
from .handlers import FlightState, make_handlers
from .mission import load_route, Mission
from .obstacles import scan_to_points
from .planner import check_planner

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
MAP_FRAME, BASE_FRAME = 'map', 'base_link'
INFO = ('smoothing', 'safety_margin', 'max_speed', 'waypoint_tolerance')   # параметри в JSON
SERVICES = {'prearm': (Trigger, 'prearm_check'), 'mode': (ModeSwitch, 'mode_switch'),
            'arm': (ArmMotors, 'arm_motors'), 'takeoff': (Takeoff, 'experimental/takeoff')}


class FlightTestNode(Node):
    def __init__(self):
        # Усі параметри - з YAML (mission.launch.py); атрибут вузла = назва параметра
        super().__init__('flight_test', automatically_declare_parameters_from_overrides=True)
        for name, parameter in self.get_parameters_by_prefix('').items():
            setattr(self, name.split('.')[-1], parameter.value)
        planner_name = check_planner(self)
        route_name, offsets = load_route(self.route_file or os.path.join(
            get_package_share_directory('fpv_coursework'), 'config', 'route_r03.yaml'))
        info = {k: getattr(self, k) for k in INFO}
        self.mission = Mission(offsets, dict(info, route=route_name, planner=planner_name))
        self.handlers = make_handlers()
        self.state = FlightState.WAITING_FOR_SYSTEM
        self.request_in_progress = False
        self.status = self.odometry = self.map_msg = self.scan = self.lidar = None
        self.map_points = self.obstacle_points = np.empty((0, 2))
        self.scan_time = self.next_prearm_at = -math.inf
        self.ground_z = self.route_start = self.abort_reason = None  # None у abort_reason - успіх
        self.prearm_started_at = self.altitude_ok_since = self.takeoff_status = None

        self.create_subscription(Status, '/ap/v1/status', lambda m: setattr(self, 'status', m), 10)
        self.create_subscription(Odometry, '/odometry', lambda m: setattr(self, 'odometry', m), 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.ap_clients = {name: self.create_client(kind, f'/ap/v1/{service}')
                           for name, (kind, service) in SERVICES.items()}
        self.cmd_vel_publisher = self.create_publisher(TwistStamped, '/ap/v1/cmd_vel', 10)
        self.path_publisher = self.create_publisher(Path, '/planned_path', LATCHED)
        self.marker_publisher = self.create_publisher(MarkerArray, '/route_markers', LATCHED)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(self.control_period, self.control_loop)
        self.get_logger().info(f'Route {route_name} ({len(offsets)} waypoints), {planner_name}, '
                               f'{info}; waiting for ArduPilot and ROS services')

    def control_loop(self):
        """Такт машини станів: обробник поточного стану (FINISHED і ERROR - без обробника)."""
        if (self.state in (FlightState.HOVERING, FlightState.FLYING)
                and self.status is not self.takeoff_status and not self.status.armed):
            self.fail(f'Drone disarmed unexpectedly ({self.state.name})')
        elif self.state in self.handlers:
            self.handlers[self.state](self)

    # --- вхідні дані ---

    def on_map(self, message):
        """Карта SLAM і центри її зайнятих клітинок (перешкоди для п. 8.4)."""
        self.map_msg, self.map_points = message, occupied_points(message, self.occupied_threshold)
        self.update_obstacles()

    def on_scan(self, message):
        """Скан, час і (точки скану в кадрі карти, поза сканера) або None без TF."""
        pose = self.lookup(message.header.frame_id)
        self.scan, self.scan_time = message, self.now()
        self.lidar = None if pose is None else (scan_to_points(message, pose), pose)
        self.update_obstacles()

    def update_obstacles(self):   # п. 8.4: зайняті клітинки карти + точки поточного скану
        lidar, points = self.lidar, self.map_points
        self.obstacle_points = points if lidar is None else np.vstack((points, lidar[0]))

    def now(self):   # час симуляції, с
        return self.get_clock().now().nanoseconds * 1e-9

    def services_ready(self):
        return all(c.service_is_ready() for c in self.ap_clients.values())

    def lookup(self, frame):
        """Поза (x, y, yaw) кадру frame у кадрі карти або None (немає TF - п. 8.5)."""
        try:
            t = self.tf_buffer.lookup_transform(MAP_FRAME, frame, Time())
        except TransformException as error:
            self.get_logger().warning(f'No transform {MAP_FRAME} -> {frame}: {error}',
                                      throttle_duration_sec=5.0)
            return None
        q, p = t.transform.rotation, t.transform.translation
        return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

    def position(self):
        pose = self.lookup(BASE_FRAME)
        return None if pose is None else pose[:2]

    # --- вихідні дані ---

    def header(self):
        return Header(frame_id=MAP_FRAME, stamp=self.get_clock().now().to_msg())

    def send_velocity(self, vx, vy):
        """Горизонтальна швидкість у кадрі карти (перевірено польотом), vz = 0."""
        message = TwistStamped(header=self.header())
        message.twist.linear.x, message.twist.linear.y = float(vx), float(vy)
        self.cmd_vel_publisher.publish(message)

    def publish_path(self, points):
        path = Path(header=self.header())
        for x, y in points:
            pose = PoseStamped(header=path.header)
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            path.poses.append(pose)
        self.path_publisher.publish(path)

    def publish_markers(self, start):   # підписи S, P1..Pn у RViz
        markers = MarkerArray()
        points = [('S', start)] + [(f'P{i}', p) for i, p in enumerate(self.mission.waypoints, 1)]
        for i, (label, (x, y)) in enumerate(points):
            m = Marker(ns='labels', id=i, type=Marker.TEXT_VIEW_FACING, text=label)
            m.header.frame_id = MAP_FRAME
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), 0.5
            m.scale.z, m.color.r, m.color.g, m.color.a = 0.4, 1.0, 1.0, 1.0
            markers.markers.append(m)
        self.marker_publisher.publish(markers)

    # --- виклики сервісів і завершення ---

    def request(self, client, request, what, accepted, next_state, on_reject=None):
        """Асинхронний виклик: accepted(відповідь) -> next_state, інакше on_reject або ERROR."""
        if self.request_in_progress:
            return
        self.request_in_progress = True
        self.get_logger().info(f'Requesting {what}')

        def done(future):
            self.request_in_progress = False
            try:
                response = future.result()
            except Exception as error:
                self.fail(f'{what} request failed: {error}')
                return
            if accepted(response):
                self.get_logger().info(f'{what}: accepted')
                self.state = next_state
            elif on_reject is not None:
                on_reject(response)
            else:
                self.fail(f'{what} rejected by ArduPilot: {response}')

        client.call_async(request).add_done_callback(done)

    def abort(self, reason):
        """Безпечне завершення (FR-12): зупинка і посадка, після неї - Mission aborted."""
        self.send_velocity(0.0, 0.0)
        self.mission.mark('route_end', self.now())
        self.get_logger().error(f'Aborting mission: {reason}; landing. {self.mission.summary()}')
        self.abort_reason = reason
        self.state = FlightState.LANDING

    def write_results(self, status, reason=''):
        self.mission.mark('end', self.now())
        if not self.results_file:
            return
        try:
            self.mission.save(self.results_file, status, reason)
            self.get_logger().info(f'Results saved to {self.results_file}')
        except OSError as error:
            self.get_logger().error(f'Cannot save results to {self.results_file}: {error}')

    def fail(self, message):
        """Помилка без можливості посадки за маршрутом (відмова сервісу, роззброєння)."""
        self.get_logger().error(message)
        self.write_results('error', message)
        self.state = FlightState.ERROR


def main(args=None):
    rclpy.init(args=args)
    try:
        node = FlightTestNode()
    except (AttributeError, OSError, ValueError) as error:   # параметри або файл маршруту
        print(f'[flight_test] Configuration error: {error}')
        rclpy.shutdown()
        return 1
    try:
        while rclpy.ok() and node.state not in (FlightState.FINISHED, FlightState.ERROR):
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        print('[flight_test] Interrupted, shutting down')  # контекст ROS уже закрито
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # повторний Ctrl+C не перериває звільнення
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0
