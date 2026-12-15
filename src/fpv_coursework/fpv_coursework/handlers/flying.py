"""
Стан FLYING: проходження маршруту P1 -> ... -> Pn (етап 8).

Цикл для кожної контрольної точки:
    план (A* за /map) -> рух за шляхом (PathFollower) ->
    точку досягнуто: нульова команда, утримання waypoint_hold_time ->
    фіксація похибки (MissionManager) -> наступна точка.
Шлях до поточної точки перебудовується кожні replan_period с від поточної
позиції (нова інформація карти). Після останньої точки - посадка.

Безпечне завершення (FR-12): немає позиції довше position_timeout або
немає шляху довше no_path_timeout -> посадка.
"""
from typing import TYPE_CHECKING, Optional

from ..flight_state import FlightState
from ..follower.path_follower import PathFollower
from ..mission.mission_manager import MissionManager
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode

LOG_PERIOD = 1.0


class FlyingHandler(FlightStateHandler):
    def __init__(self):
        self.mission: Optional[MissionManager] = None
        self.follower: Optional[PathFollower] = None
        self.last_plan_at: Optional[float] = None
        self.no_path_since: Optional[float] = None
        self.no_position_since: Optional[float] = None
        self.hold_until: Optional[float] = None
        self.last_log_at = 0.0
        self.mission_started_at = 0.0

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

        if self.mission is None:
            self.start_mission(node, position, now)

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
            node.state = FlightState.LANDING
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

        node.send_velocity(command.vx, command.vy)
        if now - self.last_log_at >= LOG_PERIOD:
            self.last_log_at = now
            node.get_logger().info(
                f"-> {self.mission.label}: position ({position[0]:.2f}; {position[1]:.2f}), "
                f"to goal {command.distance_to_goal:.2f} m, path {command.remaining_path:.2f} m, "
                f"speed {command.speed:.2f} m/s")

    # --- кроки ---

    def start_mission(self, node: "FlightTestNode", position, now: float) -> None:
        start = node.route_start or position
        waypoints = node.route.absolute(start)
        self.mission = MissionManager(waypoints)
        self.follower = PathFollower(node.follower_config)
        self.mission_started_at = now
        node.get_logger().info(
            f"Mission {node.route.name}: start (x0; y0) = ({start[0]:.2f}; {start[1]:.2f})")
        for i, (x, y) in enumerate(waypoints, 1):
            node.get_logger().info(f"  P{i}: ({x:.2f}; {y:.2f})")

    def needs_plan(self, node: "FlightTestNode", now: float) -> bool:
        # Також після невдалої спроби - не частіше replan_period (планування важке)
        return self.last_plan_at is None or now - self.last_plan_at >= node.replan_period

    def plan(self, node: "FlightTestNode", position, now: float) -> bool:
        """Будує шлях до поточної точки; False - руху немає (чекаємо або аварія)."""
        first_plan = not self.follower.has_path
        self.last_plan_at = now
        goal = self.mission.current_goal
        if node.map_msg is None:
            result_message = "no /map yet"
            ok = False
        else:
            result = node.map_planner.plan_on_map(node.map_msg, position, goal)
            ok = result.ok
            result_message = result.message
            if ok:
                self.follower.set_path(result.points)
                node.publish_path(result.points)
                self.mission.start_segment(now)
                self.no_path_since = None
                m = result.metrics
                log = node.get_logger().info if first_plan else node.get_logger().debug
                log(f"Path to {self.mission.label}: {m.path_length_m:.2f} m, {m.turns} turns, "
                    f"{m.expanded_cells} cells expanded, {m.planning_time_ms:.1f} ms")
                return True

        self.stop(node)
        self.follower.clear()
        if self.no_path_since is None:
            self.no_path_since = now
        node.get_logger().error(f"No path to {self.mission.label}: {result_message}")
        self.check_no_path_timeout(node, now)
        return False

    def check_no_path_timeout(self, node: "FlightTestNode", now: float) -> None:
        if self.no_path_since is not None and now - self.no_path_since > node.no_path_timeout:
            self.abort(node, f"no path to {self.mission.label} for "
                             f"{node.no_path_timeout:.0f} s")

    def finish_waypoint(self, node: "FlightTestNode", position, now: float) -> None:
        result = self.mission.record_reached(position, now)
        node.get_logger().info(
            f"P{result.index + 1} done: target ({result.target[0]:.2f}; {result.target[1]:.2f}), "
            f"actual ({result.actual[0]:.2f}; {result.actual[1]:.2f}), "
            f"error {result.error:.3f} m, segment {result.segment_time:.1f} s")
        self.hold_until = None
        self.follower.clear()
        self.last_plan_at = None

    def stop(self, node: "FlightTestNode") -> None:
        node.send_velocity(0.0, 0.0)

    def abort(self, node: "FlightTestNode", reason: str) -> None:
        self.stop(node)
        node.get_logger().error(f"Mission aborted: {reason}; landing")
        node.state = FlightState.LANDING
