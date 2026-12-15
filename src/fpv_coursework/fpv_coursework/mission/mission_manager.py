"""
Керування місією: послідовність контрольних точок і результати їх досягнення.

Не залежить від ROS: час і позиції передаються ззовні.
"""
from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

Point = Tuple[float, float]


@dataclass
class WaypointResult:
    index: int                  # 0 = P1
    target: Point
    actual: Point
    error: float                # м, формула (8) методичних вказівок
    reached_at: float           # с, час місії
    segment_time: float         # с, від початку руху до цієї точки


class MissionManager:
    """Поточна ціль, фіксація досягнення і перемикання на наступну точку."""

    def __init__(self, waypoints: Sequence[Point]):
        if not waypoints:
            raise ValueError('mission needs at least one waypoint')
        self.waypoints: List[Point] = list(waypoints)
        self.current_index = 0
        self.results: List[WaypointResult] = []
        self._segment_started_at: Optional[float] = None

    @property
    def finished(self) -> bool:
        return self.current_index >= len(self.waypoints)

    @property
    def current_goal(self) -> Optional[Point]:
        return None if self.finished else self.waypoints[self.current_index]

    @property
    def label(self) -> str:
        return f'P{self.current_index + 1}'

    def start_segment(self, now: float) -> None:
        if self._segment_started_at is None:
            self._segment_started_at = now

    def record_reached(self, position: Point, now: float) -> WaypointResult:
        """Фіксує досягнення поточної точки і переходить до наступної."""
        if self.finished:
            raise RuntimeError('mission already finished')
        target = self.waypoints[self.current_index]
        started = self._segment_started_at if self._segment_started_at is not None else now
        result = WaypointResult(
            index=self.current_index,
            target=target,
            actual=position,
            error=math.dist(position, target),
            reached_at=now,
            segment_time=now - started,
        )
        self.results.append(result)
        self.current_index += 1
        self._segment_started_at = None
        return result

    def summary(self) -> str:
        if not self.results:
            return 'no waypoints reached'
        errors = [r.error for r in self.results]
        return (f'{len(self.results)}/{len(self.waypoints)} waypoints, '
                f'max error {max(errors):.3f} m, mean {sum(errors) / len(errors):.3f} m')
