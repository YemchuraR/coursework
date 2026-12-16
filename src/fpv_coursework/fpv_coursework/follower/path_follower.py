"""
Виконання шляху: команда горизонтальної швидкості (розділ 8.3, FR-7, FR-8).

- v = speed_gain x відстань до контрольної точки вздовж шляху, не більше max_speed;
- перед поворотом (проміжною вершиною) - не швидше corner_speed на відстані
  corner_radius від неї;
- вершина пройдена на відстані vertex_tolerance;
- точка досягнута на відстані goal_tolerance -> нульова команда.
"""
from dataclasses import dataclass
import math

from ..planning.planner import path_length


@dataclass(frozen=True)
class FollowerConfig:
    max_speed: float = 0.7          # м/с
    speed_gain: float = 0.8         # 1/с
    goal_tolerance: float = 0.20    # м
    vertex_tolerance: float = 0.30  # м
    corner_speed: float = 0.3       # м/с
    corner_radius: float = 0.5      # м


@dataclass(frozen=True)
class FollowCommand:
    vx: float
    vy: float
    speed: float
    distance_to_goal: float   # м, по прямій
    remaining_path: float     # м, уздовж шляху
    goal_reached: bool


class PathFollower:
    def __init__(self, config):
        self.config = config
        self.path = []
        self.target_index = 0   # вершина, до якої летимо

    def set_path(self, points):
        """Новий шлях; перша точка - позиція на момент планування."""
        self.path = list(points)
        self.target_index = min(1, len(self.path) - 1)

    @property
    def has_path(self):
        return bool(self.path)

    def clear(self):
        self.path = []

    def update(self, position):
        cfg = self.config
        last = len(self.path) - 1
        to_goal = math.dist(position, self.path[-1])
        if to_goal <= cfg.goal_tolerance:
            return FollowCommand(0.0, 0.0, 0.0, to_goal, to_goal, True)

        while (self.target_index < last
               and math.dist(position, self.path[self.target_index]) <= cfg.vertex_tolerance):
            self.target_index += 1
        target = self.path[self.target_index]
        to_target = math.dist(position, target)
        remaining = to_target + path_length(self.path[self.target_index:])

        speed = min(cfg.max_speed, cfg.speed_gain * remaining)
        if self.target_index < last:  # сповільнення перед поворотом
            speed = min(speed, cfg.corner_speed
                        + cfg.speed_gain * max(0.0, to_target - cfg.corner_radius))
        vx = speed * (target[0] - position[0]) / to_target
        vy = speed * (target[1] - position[1]) / to_target
        return FollowCommand(vx, vy, speed, to_goal, remaining, False)
