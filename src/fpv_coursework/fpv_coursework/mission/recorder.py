"""
Метрики одного польоту (таблиця 7 методички) -> JSON для scripts/collect_results.py.

Для кожного сегмента зберігається план, побудований на його старті (його формує
алгоритм зі згладжуванням), і кількість перепланувань; для польоту - траєкторія,
мінімум LiDAR із точкою відбиття, блокування і зупинки (етап 9), часи.
"""
from dataclasses import asdict
import json
import math


class MissionRecorder:
    def __init__(self, info):
        self.data = {'info': dict(info), 'status': 'running', 'reason': '', 'times': {},
                     'segments': {}, 'trajectory': [], 'flown_m': 0.0,
                     'plans': 0, 'planning_time_ms_total': 0.0, 'expanded_cells_total': 0,
                     'blockages': 0, 'critical_stops': 0, 'stop_durations': [],
                     'lidar_min_m': math.inf, 'lidar_min_point': None}

    def mark(self, name, now):
        """Перша позначка часу з цією назвою (takeoff_start, route_start, ...)."""
        self.data['times'].setdefault(name, now)

    def on_plan(self, label, result):
        d = self.data
        d['plans'] += 1
        d['planning_time_ms_total'] += result.metrics.planning_time_ms
        d['expanded_cells_total'] += result.metrics.expanded_cells
        seg = d['segments'].setdefault(label, {'first_plan': None, 'plans': 0})
        seg['plans'] += 1
        if result.ok and seg['first_plan'] is None:
            seg['first_plan'] = asdict(result.metrics)

    def on_position(self, now, position):
        trajectory = self.data['trajectory']
        if trajectory:
            self.data['flown_m'] += math.dist(trajectory[-1][1:], position)
        trajectory.append((now, float(position[0]), float(position[1])))

    def on_lidar(self, distance, point):
        if distance < self.data['lidar_min_m']:
            self.data['lidar_min_m'] = distance
            self.data['lidar_min_point'] = point

    def on_waypoint(self, result):
        seg = self.data['segments'].setdefault(result.label, {'first_plan': None, 'plans': 0})
        seg.update(error_m=result.error, actual=result.actual,
                   segment_time_s=result.segment_time)

    def summary(self):
        d = self.data
        stops = d['stop_durations']
        return (f"{d['plans']} plans, {d['blockages']} blockages "
                f"({d['critical_stops']} by critical distance), "
                f"stops {len(stops)} / {sum(stops):.1f} s, "
                f"min LiDAR distance {d['lidar_min_m']:.2f} m")

    def save(self, path, status, reason=''):
        self.data.update(status=status, reason=reason)
        if not math.isfinite(self.data['lidar_min_m']):
            self.data['lidar_min_m'] = None
        with open(path, 'w') as f:
            json.dump(self.data, f, indent=1)
