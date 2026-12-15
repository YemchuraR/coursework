"""
Стан FLYING: проходження маршруту P1 -> ... -> Pn (етапи 8-9).

Цикл для кожної контрольної точки:
    план (A* за /map + поточний скан LiDAR) -> рух за шляхом (PathFollower) ->
    точку досягнуто: нульова команда, утримання waypoint_hold_time ->
    фіксація похибки (MissionManager) -> наступна точка.
Шлях до поточної точки уточнюється кожні replan_period с (нова інформація
карти). Після останньої точки - посадка.

Нова перешкода (п. 8.4, FR-9, FR-10), перевірка на кожному такті:
    1. перешкода (LiDAR або карта) на шляху попереду або ближче критичної
       відстані в напрямку руху;
    2. нульова горизонтальна швидкість, стан очікування blocked_wait_time;
    3. старий шлях скасовано, новий - від поточної позиції;
    4. новий шлях перевіряється: існує і не проходить біля перешкод;
    5. рух продовжується;
    6. немає коректного шляху blocked_timeout с -> безпечне завершення.

Безпечне завершення (FR-12): немає позиції довше position_timeout, немає
LiDAR довше scan_timeout, немає шляху довше no_path_timeout -> посадка.
"""
import math
from dataclasses import asdict
from typing import TYPE_CHECKING, Optional

import numpy as np

from ..flight_state import FlightState
from ..follower.path_follower import PathFollower
from ..mission.mission_manager import MissionManager
from ..obstacles.blockage import BlockageDetector, min_range
from ..obstacles.stats import ObstacleStats
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode

LOG_PERIOD = 1.0
MOVING_SPEED = 0.05  # м/с, нижче - напрямок руху не визначений (FR-10 не перевіряється)


class FlyingHandler(FlightStateHandler):
    def __init__(self):
        self.mission: Optional[MissionManager] = None
        self.follower: Optional[PathFollower] = None
        self.detector: Optional[BlockageDetector] = None
        self.stats = ObstacleStats()
        self.last_plan_at: Optional[float] = None
        self.no_path_since: Optional[float] = None
        self.no_position_since: Optional[float] = None
        self.hold_until: Optional[float] = None
        self.blocked_since: Optional[float] = None
        self.last_velocity = (0.0, 0.0)
        self.last_log_at = 0.0
        self.mission_started_at = 0.0
        self._last_scan = None

    def handle(self, node: "FlightTestNode") -> None:
        now = node.now_sec()
        if node.status is not None and not node.status.armed:
            node.fail("Drone disarmed unexpectedly during flight")
            return

        position = node.map_position()
        if position is None:
            self.stop(node)
            if self.no_position_since is None:
                self.no_position_since = now
            if now - self.no_position_since > node.position_timeout:
                self.abort(node, f"no position for {node.position_timeout:.1f} s")
            return
        self.no_position_since = None

        if node.scan_age() > node.scan_timeout:
            self.abort(node, f"no LiDAR data for {node.scan_timeout:.1f} s")
            return

        if self.mission is None:
            self.start_mission(node, position, now)
        node.recorder.on_position(now, position)
        self.observe_lidar(node, position)

        if self.hold_until is not None:
            self.stop(node)
            if now >= self.hold_until:
                self.finish_waypoint(node, position, now)
            return

        if self.mission.finished:
            self.stop(node)
            node.get_logger().info(
                f"Route completed in {now - self.mission_started_at:.1f} s: "
                f"{self.mission.summary()}")
            node.get_logger().info(f"Obstacles: {self.stats.summary()}")
            node.recorder.mark('route_end', now)
            node.recorder.obstacles = asdict(self.stats)
            node.state = FlightState.LANDING
            return

        if self.blocked_since is None and self.follower.has_path:
            self.check_obstacles(node, position, now)
        if self.blocked_since is not None:
            self.handle_blocked(node, position, now)
            return

        if self.needs_plan(node, now) and not self.plan(node, position, now):
            return
        if not self.follower.has_path:
            # Шляху немає: висимо, повторна спроба через replan_period
            self.stop(node)
            self.check_no_path_timeout(node, now)
            return

        command = self.follower.update(position)
        if command.goal_reached:
            self.stop(node)
            node.get_logger().info(
                f"{self.mission.label} reached (distance {command.distance_to_goal:.2f} m), "
                f"holding {node.waypoint_hold_time:.1f} s")
            self.hold_until = now + node.waypoint_hold_time
            return

        self.move(node, command.vx, command.vy)
        if now - self.last_log_at >= LOG_PERIOD:
            self.last_log_at = now
            node.get_logger().info(
                f"-> {self.mission.label}: position ({position[0]:.2f}; {position[1]:.2f}), "
                f"to goal {command.distance_to_goal:.2f} m, path {command.remaining_path:.2f} m, "
                f"speed {command.speed:.2f} m/s")

    # --- кроки місії ---

    def start_mission(self, node: "FlightTestNode", position, now: float) -> None:
        start = node.route_start or position
        waypoints = node.route.absolute(start)
        self.mission = MissionManager(waypoints)
        self.follower = PathFollower(node.follower_config)
        self.detector = BlockageDetector(node.blockage_config)
        self.mission_started_at = now
        node.recorder.mark('route_start', now)
        node.recorder.start_segment(self.mission.label, self.mission.current_goal)
        node.get_logger().info(
            f"Mission {node.route.name}: start (x0; y0) = ({start[0]:.2f}; {start[1]:.2f})")
        for i, (x, y) in enumerate(waypoints, 1):
            node.get_logger().info(f"  P{i}: ({x:.2f}; {y:.2f})")

    def needs_plan(self, node: "FlightTestNode", now: float) -> bool:
        # Також після невдалої спроби - не частіше replan_period (планування важке)
        return self.last_plan_at is None or now - self.last_plan_at >= node.replan_period

    def obstacle_points(self, node: "FlightTestNode") -> np.ndarray:
        """Точки перешкод: поточний скан LiDAR + зайняті клітинки карти."""
        lidar = node.lidar_obstacles()
        parts = [node.map_obstacles()]
        if lidar is not None:
            parts.append(lidar[0])
        return np.vstack([p.reshape(-1, 2) for p in parts])

    def plan(self, node: "FlightTestNode", position, now: float,
             after_blockage: bool = False) -> bool:
        """Будує шлях до поточної точки; False - руху немає (чекаємо або аварія)."""
        first_plan = not self.follower.has_path
        self.last_plan_at = now
        goal = self.mission.current_goal
        if node.map_msg is None:
            result_message = "no /map yet"
        else:
            lidar = node.lidar_obstacles() if node.use_lidar_in_planning else None
            extra = lidar[0] if lidar is not None else ()
            result = node.map_planner.plan_on_map(node.map_msg, position, goal, extra)
            self.stats.plans += 1
            result_message = result.message
            node.recorder.on_plan(self.mission.label, now, result.metrics if result.ok else None,
                                  result.status.name.lower(), after_blockage)
            if result.ok:
                # Перевірка нового шляху (п. 8.4, крок 4): не біля перешкод
                check = self.detector.check_path(result.points, position, 1,
                                                 self.obstacle_points(node))
                if check.blocked:
                    result_message = (f"new path passes {check.min_distance_to_path:.2f} m "
                                      f"from obstacle ({check.points_on_path} points)")
                else:
                    self.follower.set_path(result.points)
                    node.publish_path(result.points)
                    self.mission.start_segment(now)
                    self.no_path_since = None
                    m = result.metrics
                    log = (node.get_logger().info if first_plan or after_blockage
                           else node.get_logger().debug)
                    log(f"Path to {self.mission.label}: {m.path_length_m:.2f} m, "
                        f"{m.turns} turns, {m.expanded_cells} cells expanded, "
                        f"{m.planning_time_ms:.1f} ms, clearance to obstacles ahead "
                        f"{check.min_distance_to_path:.2f} m")
                    return True

        self.stop(node)
        self.follower.clear()
        if self.no_path_since is None:
            self.no_path_since = now
        node.get_logger().error(f"No path to {self.mission.label}: {result_message}")
        if not after_blockage:
            self.check_no_path_timeout(node, now)
        return False

    def check_no_path_timeout(self, node: "FlightTestNode", now: float) -> None:
        if self.no_path_since is not None and now - self.no_path_since > node.no_path_timeout:
            self.abort(node, f"no path to {self.mission.label} for "
                             f"{node.no_path_timeout:.0f} s")

    def finish_waypoint(self, node: "FlightTestNode", position, now: float) -> None:
        label = self.mission.label
        result = self.mission.record_reached(position, now)
        node.recorder.on_waypoint(label, result.actual, result.error, result.segment_time)
        if not self.mission.finished:
            node.recorder.start_segment(self.mission.label, self.mission.current_goal)
        node.get_logger().info(
            f"P{result.index + 1} done: target ({result.target[0]:.2f}; {result.target[1]:.2f}), "
            f"actual ({result.actual[0]:.2f}; {result.actual[1]:.2f}), "
            f"error {result.error:.3f} m, segment {result.segment_time:.1f} s")
        self.hold_until = None
        self.follower.clear()
        self.last_plan_at = None

    # --- перешкоди ---

    def observe_lidar(self, node: "FlightTestNode", position) -> None:
        scan = node.scan
        if scan is None or scan is self._last_scan:
            return
        self._last_scan = scan
        floor = max(scan.range_min, node.blockage_config.ignore_radius)
        distance = min_range(scan.ranges, floor, scan.range_max)
        self.stats.observe_lidar(distance)
        lidar = node.lidar_obstacles()
        if lidar is not None and math.isfinite(distance):
            # Де саме мінімум: точка відбиття у світі (для аналізу - стіна чи перешкода)
            i = int(np.flatnonzero(np.asarray(scan.ranges, dtype=float) == distance)[0])
            x, y, yaw = lidar[1]
            angle = scan.angle_min + i * scan.angle_increment + yaw
            point = (x + distance * math.cos(angle), y + distance * math.sin(angle))
            node.recorder.on_lidar(distance, point, position)

    def check_obstacles(self, node: "FlightTestNode", position, now: float) -> None:
        """Крок 1 п. 8.4: перешкода на шляху попереду або критично близько (FR-10)."""
        lidar = node.lidar_obstacles()
        vx, vy = self.last_velocity
        if lidar is not None and math.hypot(vx, vy) > MOVING_SPEED:
            scan, (_, _, scan_yaw) = node.scan, lidar[1]
            heading = math.atan2(vy, vx) - scan_yaw
            clearance = self.detector.clearance_ahead(
                scan.ranges, scan.angle_min, scan.angle_increment,
                scan.range_min, scan.range_max, heading)
            if self.detector.too_close(clearance):
                self.stats.critical_stops += 1
                self.enter_blocked(
                    node, now, f"LiDAR: obstacle {clearance:.2f} m ahead "
                               f"(critical {node.blockage_config.critical_distance:.2f} m)")
                return

        report = self.detector.check_path(self.follower.path, position,
                                          self.follower.target_index,
                                          self.obstacle_points(node))
        if report.blocked:
            x, y = report.nearest
            self.enter_blocked(
                node, now, f"obstacle on path to {self.mission.label}: "
                           f"{report.points_on_path} points, nearest ({x:.2f}; {y:.2f}) "
                           f"{report.min_distance_to_path:.2f} m from path")

    def enter_blocked(self, node: "FlightTestNode", now: float, reason: str) -> None:
        """Кроки 2-3: зупинка, очікування, старий шлях скасовано."""
        self.stop(node)
        self.blocked_since = now
        self.follower.clear()
        self.stats.blockages += 1
        self.last_plan_at = None
        node.get_logger().warning(
            f"Blocked: {reason}; stopping, waiting {node.blocked_wait_time:.1f} s, "
            f"then replanning")

    def handle_blocked(self, node: "FlightTestNode", position, now: float) -> None:
        """Кроки 3-6: новий шлях від поточної позиції або безпечне завершення."""
        self.stop(node)
        waited = now - self.blocked_since
        if waited < node.blocked_wait_time:
            return
        if self.last_plan_at is not None and now - self.last_plan_at < node.replan_period:
            return
        if self.plan(node, position, now, after_blockage=True):
            self.stats.blockage_replans += 1
            self.stats.stop_durations.append(waited)
            node.get_logger().info(
                f"Route rebuilt after blockage, stopped {waited:.1f} s; continuing "
                f"(replans after blockage: {self.stats.blockage_replans})")
            self.blocked_since = None
            return
        if waited > node.blocked_timeout:
            self.abort(node, f"no valid path to {self.mission.label} for "
                             f"{node.blocked_timeout:.0f} s after blockage")

    # --- команди ---

    def move(self, node: "FlightTestNode", vx: float, vy: float) -> None:
        self.last_velocity = (vx, vy)
        node.send_velocity(vx, vy)

    def stop(self, node: "FlightTestNode") -> None:
        self.last_velocity = (0.0, 0.0)
        node.send_velocity(0.0, 0.0)

    def abort(self, node: "FlightTestNode", reason: str) -> None:
        self.stop(node)
        if self.mission is not None:
            node.get_logger().info(f"Mission so far: {self.mission.summary()}")
            node.get_logger().info(f"Obstacles: {self.stats.summary()}")
        node.recorder.mark('route_end', node.now_sec())
        node.recorder.obstacles = asdict(self.stats)
        node.abort(reason)
