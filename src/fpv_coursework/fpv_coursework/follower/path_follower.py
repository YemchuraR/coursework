"""
Виконання шляху: команда горизонтальної швидкості до поточної вершини шляху.

Правила (розділ 8.3 методичних вказівок, FR-7, FR-8):
- шлях - ламана від поточної позиції до контрольної точки (вершини після
  згладжування), окремі клітинки не відвідуються;
- швидкість залежить від відстані: v = gain * d, де d - відстань до
  контрольної точки вздовж шляху, і не перевищує max_speed (гранична
  швидкість варіанта - програмне обмеження команди);
- перед проміжною вершиною (поворотом) швидкість обмежена так, щоб на
  відстані corner_radius від неї не перевищувати corner_speed;
- проміжна вершина вважається пройденою на відстані vertex_tolerance;
- контрольна точка досягнута на відстані goal_tolerance -> нульова команда.

Модуль не залежить від ROS.
"""
from dataclasses import dataclass
import math
from typing import List, Sequence, Tuple

Point = Tuple[float, float]


@dataclass(frozen=True)
class FollowerConfig:
    max_speed: float = 0.7          # м/с
    speed_gain: float = 0.8         # 1/с
    goal_tolerance: float = 0.20    # м
    vertex_tolerance: float = 0.30  # м
    corner_speed: float = 0.3       # м/с
    corner_radius: float = 0.5      # м

    def __post_init__(self):
        for name in ('max_speed', 'speed_gain', 'goal_tolerance', 'vertex_tolerance'):
            if not getattr(self, name) > 0.0:
                raise ValueError(f'{name} must be > 0, got {getattr(self, name)}')
        if not 0.0 < self.corner_speed <= self.max_speed:
            raise ValueError('corner_speed must be in (0, max_speed]')
        if self.corner_radius < 0.0:
            raise ValueError('corner_radius must be >= 0')


@dataclass(frozen=True)
class FollowCommand:
    vx: float
    vy: float
    speed: float
    distance_to_goal: float   # м, по прямій до контрольної точки
    remaining_path: float     # м, уздовж шляху
    target_index: int         # індекс вершини шляху, до якої рухаємось
    goal_reached: bool


class PathFollower:
    """Слідування за ламаною; стан - індекс поточної вершини."""

    def __init__(self, config: FollowerConfig):
        self.config = config
        self.path: List[Point] = []
        self.target_index = 0

    def set_path(self, points: Sequence[Point]) -> None:
        """Новий шлях (перший елемент - позиція на момент планування)."""
        if len(points) < 1:
            raise ValueError('path must contain at least one point')
        self.path = list(points)
        self.target_index = min(1, len(self.path) - 1)

    @property
    def has_path(self) -> bool:
        return bool(self.path)

    def clear(self) -> None:
        self.path = []
        self.target_index = 0

    def update(self, position: Point) -> FollowCommand:
        if not self.path:
            raise RuntimeError('no path to follow')
        cfg = self.config
        goal = self.path[-1]
        distance_to_goal = math.dist(position, goal)
        if distance_to_goal <= cfg.goal_tolerance:
            self.target_index = len(self.path) - 1
            return FollowCommand(0.0, 0.0, 0.0, distance_to_goal, distance_to_goal,
                                 self.target_index, True)

        # Пропускаємо пройдені проміжні вершини
        last = len(self.path) - 1
        while (self.target_index < last
               and math.dist(position, self.path[self.target_index]) <= cfg.vertex_tolerance):
            self.target_index += 1

        target = self.path[self.target_index]
        to_target = math.dist(position, target)
        remaining = to_target + _polyline_length(self.path[self.target_index:])

        speed = min(cfg.max_speed, cfg.speed_gain * remaining)
        if self.target_index < last:
            # Не пізніше ніж за corner_radius до повороту - не швидше corner_speed
            corner_limit = cfg.corner_speed + cfg.speed_gain * max(
                0.0, to_target - cfg.corner_radius)
            speed = min(speed, corner_limit)

        if to_target < 1e-9:
            return FollowCommand(0.0, 0.0, 0.0, distance_to_goal, remaining,
                                 self.target_index, False)
        vx = speed * (target[0] - position[0]) / to_target
        vy = speed * (target[1] - position[1]) / to_target
        return FollowCommand(vx, vy, speed, distance_to_goal, remaining,
                             self.target_index, False)


def _polyline_length(points: Sequence[Point]) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))
