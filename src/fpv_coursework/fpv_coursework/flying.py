"""Стан FLYING: P1..Pn, утримання на точках, реакція на перешкоди (п. 8.4), п. 8.5."""
import math

import numpy as np

from .follower import PathFollower
from .obstacles import check_path, nearest
from .planner import fmt, plan


class FlyingHandler:
    def __init__(self):
        self.follower = None          # None - маршрут ще не почато
        self.last_plan_at = None
        self.no_path_since = None
        self.position_at = None       # остання відома позиція
        self.hold_until = None        # утримання на досягнутій точці
        self.blocked_since = None     # зупинка перед перешкодою

    def handle(self, node):
        """Один такт; True - маршрут пройдено, далі посадка (FR-11)."""
        now = node.now()
        position = node.position()
        if not self.data_and_time_ok(node, position, now):
            return False
        if self.follower is None:
            self.start(node, position, now)
        node.mission.on_position(position)
        node.mission.on_lidar(nearest(node.scan))
        velocity, done = (0.0, 0.0), False   # нульова команда, якщо дрон не рухається за шляхом
        if self.hold_until is not None:
            self.hold(node, position, now)
        elif node.mission.finished:
            done = self.finish(node, now)
        elif self.blocked_since is not None or self.obstacle_detected(node, position, now):
            self.wait_and_replan(node, position, now)
        else:
            velocity = self.follow(node, position, now)
        node.send_velocity(*velocity)
        return done

    def data_and_time_ok(self, node, position, now):
        """FR-12, п. 8.5: немає позиції чи LiDAR, тайм-аут ділянки чи місії -> посадка."""
        if position is not None or self.position_at is None:
            self.position_at = now
        m = node.mission
        segment = now - (m.segment_started_at if m.segment_started_at is not None else now)
        for failed, reason in (
                (now - self.position_at > node.position_timeout, 'no position (TF)'),
                (now - node.scan_time > node.scan_timeout, 'no LiDAR data'),
                (now - m.data['times'].get('route_start', now) > node.mission_timeout,
                 f'mission timeout {node.mission_timeout:.0f} s'),
                (segment > node.segment_timeout, f'{m.label} not reached in time')):
            if failed:
                node.abort(reason)
                return False
        if position is None:
            node.send_velocity(0.0, 0.0)
        return position is not None

    def start(self, node, position, now):
        start = node.route_start or position
        node.mission.set_start(start)
        node.mission.mark('route_start', now)
        self.follower = PathFollower(node)
        node.publish_markers(start)
        points = ', '.join(f'P{i} {fmt(p)}' for i, p in enumerate(node.mission.waypoints, 1))
        node.get_logger().info(f'Mission: start {fmt(start)}, {points}')

    def follow(self, node, position, now):
        label = node.mission.label
        if self.last_plan_at is None or now - self.last_plan_at >= node.replan_period:
            self.build_path(node, position, now)
        if not self.follower.path:   # шляху немає: висимо, повтор через replan_period
            if now - self.no_path_since > node.no_path_timeout:
                node.abort(f'no path to {label} for {node.no_path_timeout:.0f} s')
            return 0.0, 0.0
        command = self.follower.update(position)
        if command is None:
            self.hold_until = now + node.waypoint_hold_time
            node.get_logger().info(f'{label} reached, holding {node.waypoint_hold_time:.1f} s')
            return 0.0, 0.0
        vx, vy, speed, to_goal = command
        node.get_logger().info(f'-> {label}: position {fmt(position)}, to goal {to_goal:.2f} m, '
                               f'speed {speed:.2f} m/s', throttle_duration_sec=1.0)
        return vx, vy

    def build_path(self, node, position, now):
        """Шлях від поточної позиції до поточної точки за картою і поточним сканом."""
        self.last_plan_at = now
        label = node.mission.label
        if node.map_msg is None:
            points, error = None, 'no /map yet'
        else:
            points, metrics, error = plan(node.map_msg, position, node.mission.goal, node,
                                          () if node.lidar is None else node.lidar[0])
            node.mission.on_plan(metrics, points is not None)
            # П. 8.4, крок 4: новий шлях не повинен проходити біля перешкод
            if points and check_path(node, points, position, 1, self.obstacles(node))[0]:
                points, error = None, 'new path passes too close to an obstacle'
        if points is None:
            self.follower.path = []
            if self.no_path_since is None:
                self.no_path_since = now
            node.get_logger().error(f'No path to {label}: {error}')
            return False
        if not self.follower.path:
            node.get_logger().info(
                f'Path to {label}: {metrics.path_length_m:.2f} m, {metrics.turns} turns, '
                f'{metrics.expanded_cells} cells expanded, {metrics.planning_time_ms:.1f} ms')
        self.follower.set_path(points)
        node.publish_path(points)
        node.mission.start_segment(now)
        self.no_path_since = None
        return True

    def hold(self, node, position, now):
        """FR-8: нульова команда на точці, потім фіксація похибки."""
        if now < self.hold_until:
            return
        label, target, error, seconds = node.mission.reached(position, now)
        node.get_logger().info(f'{label} done: target {fmt(target)}, actual {fmt(position)}, '
                               f'error {error:.3f} m, segment {seconds:.1f} s')
        self.hold_until = None
        self.follower.path = []
        self.last_plan_at = None

    def finish(self, node, now):
        node.mission.mark('route_end', now)
        seconds = now - node.mission.data['times']['route_start']
        node.get_logger().info(f'Route completed in {seconds:.1f} s: {node.mission.summary()}')
        return True

    def obstacles(self, node):
        """Перешкоди: зайняті клітинки карти і точки поточного скану."""
        lidar = node.lidar
        return node.map_points if lidar is None else np.vstack((node.map_points, lidar[0]))

    def obstacle_detected(self, node, position, now):
        """Крок 1: перешкода ближче критичної відстані за курсом (FR-10) або на шляху."""
        if not self.follower.path:
            return False
        lidar = node.lidar
        if lidar is not None:   # курс - на вершину шляху, до якої летимо
            target = self.follower.path[self.follower.target]
            heading = math.atan2(target[1] - position[1], target[0] - position[0]) - lidar[1][2]
            ahead = nearest(node.scan, heading, math.radians(node.critical_half_angle_deg))
            if ahead < node.critical_distance:
                node.mission.data['critical_stops'] += 1
                return self.stop_blocked(node, now, f'LiDAR: obstacle {ahead:.2f} m ahead')
        blocked, count, distance, point = check_path(
            node, self.follower.path, position, self.follower.target, self.obstacles(node))
        return blocked and self.stop_blocked(
            node, now, f'obstacle on path to {node.mission.label}: {count} points, '
                       f'nearest {fmt(point)} {distance:.2f} m from path')

    def stop_blocked(self, node, now, reason):
        """Кроки 2-3: зупинка, очікування, старий шлях скасовано."""
        self.follower.path = []
        self.blocked_since = now
        self.last_plan_at = None
        node.mission.data['blockages'] += 1
        node.get_logger().warning(f'Blocked: {reason}; stopping, then replanning')
        return True

    def wait_and_replan(self, node, position, now):
        """Кроки 3-6: новий шлях від поточної позиції або безпечне завершення."""
        waited = now - self.blocked_since
        if waited < node.blocked_wait_time:
            return
        if self.last_plan_at is not None and now - self.last_plan_at < node.replan_period:
            return
        if self.build_path(node, position, now):
            node.mission.data['stop_durations'].append(waited)
            node.get_logger().info(f'Route rebuilt after blockage, stopped {waited:.1f} s')
            self.blocked_since = None
        elif waited > node.blocked_timeout:
            node.abort(f'no valid path to {node.mission.label} for '
                       f'{node.blocked_timeout:.0f} s after blockage')
