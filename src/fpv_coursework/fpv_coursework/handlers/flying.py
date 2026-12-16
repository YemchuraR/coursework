"""
Стан FLYING: маршрут P1 -> ... -> Pn, реакція на перешкоди, посадка (етапи 8-9).

Кожен такт (10 Гц):
    1. немає позиції / LiDAR довше тайм-ауту -> посадка (FR-12);
    2. точку досягнуто -> нульова команда, утримання, фіксація похибки, наступна точка;
    3. перешкода на шляху або ближче критичної відстані -> зупинка (п. 8.4, FR-10);
    4. зупинено: через blocked_wait_time - новий шлях від поточної позиції;
       немає шляху blocked_timeout -> посадка з Mission aborted;
    5. інакше - рух за шляхом; шлях уточнюється кожні replan_period
       (немає шляху no_path_timeout -> посадка).
"""
import math

import numpy as np

from ..flight_state import FlightState
from ..follower.path_follower import PathFollower
from ..mission.mission_manager import MissionManager
from ..obstacles.blockage import check_path, clearance_ahead, nearest_return


class FlyingHandler:
    def __init__(self):
        self.mission = None
        self.follower = None
        self.last_plan_at = None      # коли будували шлях востаннє
        self.no_path_since = None
        self.no_position_since = None
        self.hold_until = None        # утримання на досягнутій точці
        self.blocked_since = None     # зупинка перед перешкодою
        self.velocity = (0.0, 0.0)    # остання команда (напрямок руху для FR-10)
        self.last_log_at = 0.0

    def handle(self, node):
        now = node.now_sec()
        if node.status is not None and not node.status.armed:
            node.fail('Drone disarmed unexpectedly during flight')
            return
        position = node.map_position()
        if not self.sensors_ok(node, position, now):
            return
        if self.mission is None:
            self.start_mission(node, position, now)
        node.recorder.on_position(now, position)
        self.record_lidar(node)

        if self.hold_until is not None:
            self.hold_on_waypoint(node, position, now)
        elif self.mission.finished:
            self.finish_route(node, now)
        elif self.blocked_since is not None or self.obstacle_detected(node, position, now):
            self.handle_blocked(node, position, now)
        else:
            self.follow(node, position, now)

    # --- кроки ---

    def sensors_ok(self, node, position, now):
        if position is None:
            self.stop(node)
            self.no_position_since = self.no_position_since or now
            if now - self.no_position_since > node.position_timeout:
                self.abort(node, f'no position for {node.position_timeout:.1f} s')
            return False
        self.no_position_since = None
        if node.scan_age() > node.scan_timeout:
            self.abort(node, f'no LiDAR data for {node.scan_timeout:.1f} s')
            return False
        return True

    def start_mission(self, node, position, now):
        start = node.route_start or position
        self.mission = MissionManager(node.route.absolute(start))
        self.follower = PathFollower(node.follower_config)
        node.recorder.mark('route_start', now)
        node.publish_markers(start, self.mission.waypoints)
        node.get_logger().info(
            f'Mission {node.route.name}: start ({start[0]:.2f}; {start[1]:.2f})')
        for i, (x, y) in enumerate(self.mission.waypoints, 1):
            node.get_logger().info(f'  P{i}: ({x:.2f}; {y:.2f})')

    def follow(self, node, position, now):
        if self.last_plan_at is None or now - self.last_plan_at >= node.replan_period:
            self.plan(node, position, now)
        if not self.follower.has_path:
            # Шляху немає: висимо, повтор через replan_period
            self.stop(node)
            if now - self.no_path_since > node.no_path_timeout:
                self.abort(node, f'no path to {self.mission.label} '
                                 f'for {node.no_path_timeout:.0f} s')
            return
        command = self.follower.update(position)
        if command.goal_reached:
            self.stop(node)
            self.hold_until = now + node.waypoint_hold_time
            node.get_logger().info(f'{self.mission.label} reached, holding '
                                   f'{node.waypoint_hold_time:.1f} s')
            return
        self.velocity = (command.vx, command.vy)
        node.send_velocity(command.vx, command.vy)
        if now - self.last_log_at >= 1.0:
            self.last_log_at = now
            node.get_logger().info(
                f'-> {self.mission.label}: position ({position[0]:.2f}; {position[1]:.2f}), '
                f'to goal {command.distance_to_goal:.2f} m, speed {command.speed:.2f} m/s')

    def plan(self, node, position, now):
        """Шлях від поточної позиції до поточної точки (карта + поточний скан)."""
        self.last_plan_at = now
        label = self.mission.label
        if node.map_msg is None:
            ok, message = False, 'no /map yet'
        else:
            lidar = node.lidar_points() if node.use_lidar_in_planning else None
            result = node.map_planner.plan(node.map_msg, position, self.mission.current_goal,
                                           lidar[0] if lidar else ())
            node.recorder.on_plan(label, result)
            ok, message = result.ok, result.message
            # П. 8.4, крок 4: новий шлях не повинен проходити біля перешкод
            if ok and check_path(node.blockage_config, result.points, position, 1,
                                 self.obstacle_points(node))[0]:
                ok, message = False, 'new path passes too close to an obstacle'
        if ok:
            first = not self.follower.has_path
            self.follower.set_path(result.points)
            node.publish_path(result.points)
            self.mission.start_segment(now)
            self.no_path_since = None
            if first:
                m = result.metrics
                node.get_logger().info(
                    f'Path to {label}: {m.path_length_m:.2f} m, {m.turns} turns, '
                    f'{m.expanded_cells} cells expanded, {m.planning_time_ms:.1f} ms')
            return True
        self.stop(node)
        self.follower.clear()
        self.no_path_since = self.no_path_since or now
        node.get_logger().error(f'No path to {label}: {message}')
        return False

    def hold_on_waypoint(self, node, position, now):
        """FR-8: нульова команда на точці, потім фіксація похибки."""
        self.stop(node)
        if now < self.hold_until:
            return
        result = self.mission.record_reached(position, now)
        node.recorder.on_waypoint(result)
        node.get_logger().info(
            f'{result.label} done: target ({result.target[0]:.2f}; {result.target[1]:.2f}), '
            f'actual ({result.actual[0]:.2f}; {result.actual[1]:.2f}), '
            f'error {result.error:.3f} m, segment {result.segment_time:.1f} s')
        self.hold_until = None
        self.follower.clear()
        self.last_plan_at = None

    def finish_route(self, node, now):
        """FR-11: після останньої точки - посадка."""
        self.stop(node)
        node.recorder.mark('route_end', now)
        node.get_logger().info(f'Route completed in {now - self.mission_start(node):.1f} s: '
                               f'{self.mission.summary()}')
        node.get_logger().info(f'Obstacles: {node.recorder.summary()}')
        node.state = FlightState.LANDING

    # --- перешкоди (п. 8.4, FR-9, FR-10) ---

    def obstacle_points(self, node):
        lidar = node.lidar_points()
        points = node.map_obstacles()
        return points if lidar is None else np.vstack((points, lidar[0]))

    def obstacle_detected(self, node, position, now):
        """Крок 1: перешкода критично близько за курсом або на шляху попереду."""
        if not self.follower.has_path:
            return False
        cfg = node.blockage_config
        lidar = node.lidar_points()
        if lidar is not None and math.hypot(*self.velocity) > 0.05:
            heading = math.atan2(self.velocity[1], self.velocity[0]) - lidar[1][2]
            clearance = clearance_ahead(cfg, node.scan, heading)
            if clearance < cfg.critical_distance:
                node.recorder.data['critical_stops'] += 1
                return self.enter_blocked(node, now, f'LiDAR: obstacle {clearance:.2f} m ahead')
        blocked, count, distance, nearest = check_path(
            cfg, self.follower.path, position, self.follower.target_index,
            self.obstacle_points(node))
        if blocked:
            return self.enter_blocked(
                node, now, f'obstacle on path to {self.mission.label}: {count} points, '
                           f'nearest ({nearest[0]:.2f}; {nearest[1]:.2f}) '
                           f'{distance:.2f} m from path')
        return False

    def enter_blocked(self, node, now, reason):
        """Кроки 2-3: зупинка, очікування, старий шлях скасовано."""
        self.stop(node)
        self.follower.clear()
        self.blocked_since = now
        self.last_plan_at = None
        node.recorder.data['blockages'] += 1
        node.get_logger().warning(f'Blocked: {reason}; stopping, then replanning')
        return True

    def handle_blocked(self, node, position, now):
        """Кроки 3-6: новий шлях від поточної позиції або безпечне завершення."""
        self.stop(node)
        waited = now - self.blocked_since
        if waited < node.blocked_wait_time:
            return
        if self.last_plan_at is not None and now - self.last_plan_at < node.replan_period:
            return
        if self.plan(node, position, now):
            node.recorder.data['stop_durations'].append(waited)
            node.get_logger().info(f'Route rebuilt after blockage, stopped {waited:.1f} s')
            self.blocked_since = None
        elif waited > node.blocked_timeout:
            self.abort(node, f'no valid path to {self.mission.label} for '
                             f'{node.blocked_timeout:.0f} s after blockage')

    # --- допоміжне ---

    def record_lidar(self, node):
        lidar = node.lidar_points()
        if lidar is not None:
            node.recorder.on_lidar(*nearest_return(node.scan, lidar[1]))

    def mission_start(self, node):
        return node.recorder.data['times']['route_start']

    def stop(self, node):
        self.velocity = (0.0, 0.0)
        node.send_velocity(0.0, 0.0)

    def abort(self, node, reason):
        self.stop(node)
        if self.mission is not None:
            node.get_logger().info(f'Mission so far: {self.mission.summary()}')
            node.get_logger().info(f'Obstacles: {node.recorder.summary()}')
        node.recorder.mark('route_end', node.now_sec())
        node.abort(reason)
