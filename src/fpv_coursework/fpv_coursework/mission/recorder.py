"""
Запис результатів одного польоту для експериментів (розділ 9-10 методички).

Не залежить від ROS. Вузол місії наповнює запис під час польоту і зберігає
його в JSON (параметр results_file); scripts/collect_results.py зводить
JSON-файли в CSV.
"""
from dataclasses import asdict, dataclass, field
import json
import math
from typing import Dict, List, Optional, Tuple

Point = Tuple[float, float]


@dataclass
class PlanRecord:
    time: float
    status: str
    path_length_m: float = 0.0
    raw_path_length_m: float = 0.0
    planning_time_ms: float = 0.0
    expanded_cells: int = 0
    straight_moves: int = 0
    diagonal_moves: int = 0
    turns: int = 0
    unknown_cells_on_path: int = 0
    waypoints: int = 0
    after_blockage: bool = False


@dataclass
class SegmentRecord:
    label: str
    target: Point
    plans: List[PlanRecord] = field(default_factory=list)
    reached: bool = False
    actual: Optional[Point] = None
    error_m: Optional[float] = None
    segment_time_s: Optional[float] = None
    flown_m: float = 0.0


class MissionRecorder:
    def __init__(self, info: Dict):
        self.info = dict(info)
        self.segments: Dict[str, SegmentRecord] = {}
        self.trajectory: List[Tuple[float, float, float]] = []  # t, x, y
        self.flown_m = 0.0
        self.lidar_min_m = math.inf
        self.lidar_min_point: Optional[Point] = None
        self.lidar_min_position: Optional[Point] = None
        self.times: Dict[str, float] = {}
        self.obstacles: Dict = {}
        self.status = 'running'
        self.reason = ''
        self._current: Optional[str] = None

    # --- події польоту ---

    def mark(self, name: str, now: float) -> None:
        """Позначка часу (takeoff_start, route_start, route_end, landed)."""
        self.times.setdefault(name, now)

    def start_segment(self, label: str, target: Point) -> None:
        self.segments.setdefault(label, SegmentRecord(label, tuple(target)))
        self._current = label

    def on_plan(self, label: str, now: float, metrics=None, status: str = 'ok',
                after_blockage: bool = False) -> None:
        rec = PlanRecord(now, status, after_blockage=after_blockage)
        if metrics is not None:
            for name in ('path_length_m', 'raw_path_length_m', 'planning_time_ms',
                         'expanded_cells', 'straight_moves', 'diagonal_moves', 'turns',
                         'unknown_cells_on_path', 'waypoints'):
                setattr(rec, name, getattr(metrics, name))
        self.segments[label].plans.append(rec)

    def on_position(self, now: float, position: Point) -> None:
        if self.trajectory:
            step = math.dist(self.trajectory[-1][1:], position)
            self.flown_m += step
            if self._current is not None:
                self.segments[self._current].flown_m += step
        self.trajectory.append((now, float(position[0]), float(position[1])))

    def on_lidar(self, distance: float, point: Point, position: Point) -> None:
        if distance < self.lidar_min_m:
            self.lidar_min_m = distance
            self.lidar_min_point = (float(point[0]), float(point[1]))
            self.lidar_min_position = (float(position[0]), float(position[1]))

    def on_waypoint(self, label: str, actual: Point, error: float, segment_time: float) -> None:
        seg = self.segments[label]
        seg.reached = True
        seg.actual = (float(actual[0]), float(actual[1]))
        seg.error_m = float(error)
        seg.segment_time_s = float(segment_time)

    def finish(self, status: str, reason: str = '', obstacles: Optional[Dict] = None) -> None:
        self.status = status
        self.reason = reason
        if obstacles is not None:
            self.obstacles = dict(obstacles)

    # --- результат ---

    def to_dict(self) -> Dict:
        def clean(value):
            if isinstance(value, float) and not math.isfinite(value):
                return None
            if isinstance(value, dict):
                return {k: clean(v) for k, v in value.items()}
            if isinstance(value, (list, tuple)):
                return [clean(v) for v in value]
            return value

        return clean({
            'info': self.info,
            'status': self.status,
            'reason': self.reason,
            'times': self.times,
            'flown_m': self.flown_m,
            'lidar_min_m': self.lidar_min_m,
            'lidar_min_point': self.lidar_min_point,
            'lidar_min_position': self.lidar_min_position,
            'obstacles': self.obstacles,
            'segments': [asdict(s) for s in self.segments.values()],
            'trajectory': self.trajectory,
        })

    def save(self, path: str) -> None:
        with open(path, 'w') as f:
            json.dump(self.to_dict(), f, indent=1)
