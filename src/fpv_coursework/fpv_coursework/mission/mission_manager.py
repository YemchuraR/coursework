"""Послідовність контрольних точок P1..Pn і похибка досягнення (формула 8)."""
from dataclasses import dataclass
import math


@dataclass
class WaypointResult:
    label: str
    target: tuple
    actual: tuple
    error: float         # м, відстань від фактичної позиції до точки
    segment_time: float  # с, від першого шляху до точки


class MissionManager:
    def __init__(self, waypoints):
        self.waypoints = list(waypoints)
        self.current_index = 0
        self.results = []
        self.segment_started_at = None

    @property
    def finished(self):
        return self.current_index >= len(self.waypoints)

    @property
    def current_goal(self):
        return None if self.finished else self.waypoints[self.current_index]

    @property
    def label(self):
        return f'P{self.current_index + 1}'

    def start_segment(self, now):
        if self.segment_started_at is None:
            self.segment_started_at = now

    def record_reached(self, position, now):
        """Фіксує поточну точку і переходить до наступної."""
        target = self.current_goal
        started = self.segment_started_at if self.segment_started_at is not None else now
        result = WaypointResult(self.label, target, tuple(position),
                                math.dist(position, target), now - started)
        self.results.append(result)
        self.current_index += 1
        self.segment_started_at = None
        return result

    def summary(self):
        if not self.results:
            return 'no waypoints reached'
        errors = [r.error for r in self.results]
        return (f'{len(self.results)}/{len(self.waypoints)} waypoints, '
                f'max error {max(errors):.3f} m, mean {sum(errors) / len(errors):.3f} m')
