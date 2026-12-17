"""Рух за шляхом (8.3, FR-7, FR-8): v = speed_gain x залишок шляху <= max_speed."""
import math

from .planner import path_length


class PathFollower:
    def __init__(self, cfg):
        self.cfg = cfg
        self.path = []
        self.target = 0   # індекс вершини, до якої летимо

    def set_path(self, points):
        """Новий шлях; перша точка - позиція на момент планування."""
        self.path = list(points)
        self.target = min(1, len(self.path) - 1)

    def update(self, position):
        """(vx, vy, швидкість, відстань до точки) або None - точку досягнуто."""
        cfg = self.cfg
        last = len(self.path) - 1
        to_goal = math.dist(position, self.path[-1])
        if to_goal <= cfg.waypoint_tolerance:
            return None
        while (self.target < last
               and math.dist(position, self.path[self.target]) <= cfg.vertex_tolerance):
            self.target += 1
        target = self.path[self.target]
        to_target = math.dist(position, target)
        speed = min(cfg.max_speed,
                    cfg.speed_gain * (to_target + path_length(self.path[self.target:])))
        if self.target < last:  # сповільнення перед поворотом
            speed = min(speed, cfg.corner_speed
                        + cfg.speed_gain * max(0.0, to_target - cfg.corner_radius))
        return (speed * (target[0] - position[0]) / to_target,
                speed * (target[1] - position[1]) / to_target, speed, to_goal)
