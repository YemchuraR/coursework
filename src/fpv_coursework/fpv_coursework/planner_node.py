"""
Вузол планування маршруту (етап 7).

Будує шлях від поточної позиції дрона до поточної контрольної точки за
картою /map і публікує nav_msgs/Path. У режимі перегляду (preview_route)
додатково будує ланцюжок поточна позиція -> P[i] -> P[i+1] -> ... -> P[n].

Теми:
    /map               (sub) nav_msgs/OccupancyGrid від SLAM
    /planned_path      (pub) шлях до поточної точки
    /route_preview     (pub) шлях через усі точки, що лишились
    /route_markers     (pub) контрольні точки і старт для RViz
    /planner/status    (pub) 'ok' або статус помилки з поясненням (FR-12)
"""
import os
import signal
import time
from typing import List, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .mapping.grid import GridGeometry
from .mapping.inflation import grid_from_data
from .mapping.planning_grid import build_planning_grid
from .mission.route import load_route
from .planning.base import PlanResult
from .planning.registry import create_planner
from .planning.service import plan_path

Point = Tuple[float, float]

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class RoutePlannerNode(Node):
    """Планування шляху за маршрутом і публікація для RViz / виконавця."""

    def __init__(self):
        super().__init__('route_planner')
        default_route = os.path.join(
            get_package_share_directory('fpv_coursework'), 'config', 'route_r03.yaml')

        p = self.declare_parameter
        self.route_file = p('route_file', default_route).value
        self.map_frame = p('map_frame', 'map').value
        self.base_frame = p('base_frame', 'base_link').value
        self.algorithm = p('planner.algorithm', 'astar').value
        self.neighbors = p('planner.neighbors', 4).value
        self.heuristic = p('planner.heuristic', 'manhattan').value
        self.heuristic_weight = p('planner.heuristic_weight', 1.0).value
        self.safety_margin = p('safety_margin', 0.5).value
        self.occupied_threshold = p('occupied_threshold', 65).value
        self.unknown_cost = p('unknown_cost', 3.0).value
        self.smoothing = p('smoothing', 'until_stable').value
        self.map_padding = p('map_padding', 1.0).value
        self.current_waypoint = p('current_waypoint', 0).value
        self.preview_route = p('preview_route', True).value
        self.replan_period = p('replan_period', 2.0).value
        self.waypoint_tolerance = p('waypoint_tolerance', 0.2).value

        self.planner = create_planner(
            self.algorithm, neighbors=self.neighbors, heuristic=self.heuristic,
            heuristic_weight=self.heuristic_weight)
        self.route = load_route(self.route_file)

        self.map_msg: Optional[OccupancyGrid] = None
        self.start: Optional[Point] = None
        self.waypoints: List[Point] = []
        self._last_log_signature = {}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, LATCHED)
        self.path_pub = self.create_publisher(Path, '/planned_path', LATCHED)
        self.preview_pub = self.create_publisher(Path, '/route_preview', LATCHED)
        self.marker_pub = self.create_publisher(MarkerArray, '/route_markers', LATCHED)
        self.status_pub = self.create_publisher(String, '/planner/status', LATCHED)
        self.create_timer(self.replan_period, self.replan)

        self.get_logger().info(
            f'Route {self.route.name}: {len(self.route)} waypoints from {self.route_file}')
        self.get_logger().info(
            f'Planner {self.planner.name}, safety margin {self.safety_margin:.2f} m, '
            f'unknown cost {self.unknown_cost:g}, smoothing {self.smoothing}')

    # --- вхідні дані ---

    def map_callback(self, msg: OccupancyGrid) -> None:
        self.map_msg = msg

    def current_position(self) -> Optional[Point]:
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException as error:
            self.get_logger().warning(
                f'No transform {self.map_frame} -> {self.base_frame}: {error}',
                throttle_duration_sec=5.0)
            return None
        return t.transform.translation.x, t.transform.translation.y

    # --- планування ---

    def replan(self) -> None:
        if self.map_msg is None:
            self.get_logger().info('Waiting for /map...', throttle_duration_sec=5.0)
            return
        position = self.current_position()
        if position is None:
            return
        if self.start is None:
            self.anchor_route(position)
        if self.current_waypoint >= len(self.waypoints):
            return

        t0 = time.perf_counter()
        info = self.map_msg.info
        geometry = GridGeometry.from_map_info(info)
        values = grid_from_data(self.map_msg.data, info.width, info.height)
        grid = build_planning_grid(
            values, geometry, self.safety_margin, self.unknown_cost,
            self.occupied_threshold, include_points=[position] + self.waypoints,
            padding=self.map_padding)
        grid_ms = (time.perf_counter() - t0) * 1000.0

        targets = self.waypoints[self.current_waypoint:]
        if not self.preview_route:
            targets = targets[:1]
        segment_start = position
        results = []
        for offset, goal in enumerate(targets):
            index = self.current_waypoint + offset
            result = plan_path(self.planner, grid, segment_start, goal, self.smoothing)
            # Час планування включає підготовку карти (розділ 10 методички)
            result.metrics.planning_time_ms += grid_ms
            self.log_result(index, segment_start, goal, result)
            results.append(result)
            if not result.ok:
                break
            segment_start = goal

        current = results[0]
        self.path_pub.publish(self.to_path(current.points))
        preview_points = [pt for r in results if r.ok for pt in r.points]
        self.preview_pub.publish(self.to_path(preview_points))
        self.status_pub.publish(String(
            data='ok' if current.ok else f'{current.status.value}: {current.message}'))
        self.publish_markers()

    def anchor_route(self, position: Point) -> None:
        self.start = position
        self.waypoints = self.route.absolute(position)
        self.get_logger().info(f'Start position (x0; y0) = ({position[0]:.2f}; {position[1]:.2f})')
        for i, (x, y) in enumerate(self.waypoints, 1):
            self.get_logger().info(f'  P{i}: ({x:.2f}; {y:.2f})')

    def log_result(self, index: int, start: Point, goal: Point, result: PlanResult) -> None:
        m = result.metrics
        signature = (result.status, round(m.path_length_m, 2), m.turns)
        if self._last_log_signature.get(index) == signature:
            return
        self._last_log_signature[index] = signature
        label = f'P{index + 1} ({goal[0]:.2f}; {goal[1]:.2f})'
        if not result.ok:
            self.get_logger().error(f'No path to {label}: {result.message}')
            return
        self.get_logger().info(
            f'Path to {label}: {m.path_length_m:.2f} m (raw {m.raw_path_length_m:.2f} m), '
            f'{m.waypoints} points, {m.turns} turns, moves {m.straight_moves} straight / '
            f'{m.diagonal_moves} diagonal, {m.expanded_cells} cells expanded, '
            f'{m.unknown_cells_on_path} unknown, {m.planning_time_ms:.1f} ms')

    # --- повідомлення ---

    def to_path(self, points: List[Point]) -> Path:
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
        return path

    def publish_markers(self) -> None:
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        points = [('S', self.start)] + [(f'P{i}', wp) for i, wp in enumerate(self.waypoints, 1)]
        for marker_id, (label, (x, y)) in enumerate(points):
            is_current = label == f'P{self.current_waypoint + 1}'
            sphere = Marker()
            sphere.header.frame_id = self.map_frame
            sphere.header.stamp = stamp
            sphere.ns = 'waypoints'
            sphere.id = marker_id
            sphere.type = Marker.SPHERE if label != 'S' else Marker.CUBE
            sphere.pose.position.x, sphere.pose.position.y = float(x), float(y)
            sphere.pose.orientation.w = 1.0
            # Діаметр = 2 x допуск досягнення точки
            size = 2.0 * self.waypoint_tolerance
            sphere.scale.x = sphere.scale.y = sphere.scale.z = size
            sphere.color.a = 0.8
            if label == 'S':
                sphere.color.g = 0.8
            elif is_current:
                sphere.color.r, sphere.color.g = 1.0, 0.5
            else:
                sphere.color.b, sphere.color.g = 1.0, 0.4
            text = Marker()
            text.header = sphere.header
            text.ns = 'labels'
            text.id = marker_id
            text.type = Marker.TEXT_VIEW_FACING
            text.pose.position.x, text.pose.position.y = float(x), float(y)
            text.pose.position.z = 0.5
            text.pose.orientation.w = 1.0
            text.scale.z = 0.4
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            text.text = label
            markers.markers += [sphere, text]
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = RoutePlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
