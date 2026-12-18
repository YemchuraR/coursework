"""Рух за шляхом (8.3, FR-7, FR-8): ціль на лінії шляху, v = speed_gain x залишок <= max_speed."""
import math

from .planner import path_length

VERTEX_REACHED = 0.05   # м, вершину пройдено, якщо дрон ближче (або проєкція за нею)


def project(position, a, b):
    """Параметр t проєкції точки на пряму a-b (0 - a, 1 - b; без обмеження)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    if length2 == 0.0:
        return 1.0
    return ((position[0] - a[0]) * dx + (position[1] - a[1]) * dy) / length2


class PathFollower:
    """
    Ціль - точка на шляху за lookahead_distance попереду проєкції дрона, не за вершиною.

    Дрон доходить до вершини і лише тоді повертає: кут не зрізається, відхилення від
    шляху (а з ним і від відступу, закладеного в план) обмежене.
    """

    def __init__(self, cfg):
        self.cfg = cfg
        self.path = []
        self.target = 0   # індекс кінця поточного відрізка (вершина, до якої летимо)

    def set_path(self, points):
        """Новий шлях; перша точка - позиція на момент планування."""
        self.path = list(points)
        self.target = min(1, len(self.path) - 1)

    def update(self, position):
        """(vx, vy, швидкість, відстань до точки) або None - точку досягнуто."""
        cfg, path = self.cfg, self.path
        last = len(path) - 1
        to_goal = math.dist(position, path[-1])
        if to_goal <= cfg.waypoint_tolerance:
            return None
        while self.target < last and (
                project(position, path[self.target - 1], path[self.target]) >= 1.0
                or math.dist(position, path[self.target]) <= VERTEX_REACHED):
            self.target += 1
        a, b = path[max(self.target - 1, 0)], path[self.target]
        t = min(max(project(position, a, b), 0.0), 1.0)
        to_vertex = (1.0 - t) * math.dist(a, b)          # вздовж шляху до кінця відрізка
        step = min(cfg.lookahead_distance, to_vertex)
        k = t + (step / math.dist(a, b) if to_vertex > 0.0 else 0.0)
        aim = (a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k)
        to_aim = max(math.dist(position, aim), 1e-9)
        speed = min(cfg.max_speed,
                    cfg.speed_gain * (to_vertex + path_length(path[self.target:])))
        if self.target < last:  # сповільнення перед поворотом
            speed = min(speed, cfg.corner_speed
                        + cfg.speed_gain * max(0.0, to_vertex - cfg.corner_radius))
        return (speed * (aim[0] - position[0]) / to_aim,
                speed * (aim[1] - position[1]) / to_aim, speed, to_goal)
