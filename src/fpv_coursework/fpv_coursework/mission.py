"""Маршрут (FR-4), точки x = x0 - dx, y = y0 - dy (3-4), похибка (8), метрики -> JSON."""
import json
import math

import yaml

MIN_WAYPOINTS = 4  # FR-4


def load_route(path):
    """(назва, [(dx, dy), ...]); помилка формату -> ValueError (п. 8.5)."""
    with open(path, encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    try:
        name = str(data['route'].get('name', 'unnamed'))
        offsets = [(float(dx), float(dy)) for dx, dy in data['route']['waypoints']]
    except (AttributeError, KeyError, TypeError, ValueError) as error:
        raise ValueError(f'invalid route file {path}: {error!r}') from None
    if not all(math.isfinite(v) for point in offsets for v in point):
        raise ValueError(f'route waypoints must be finite numbers: {path}')
    if len(offsets) < MIN_WAYPOINTS:
        raise ValueError(f'route needs at least {MIN_WAYPOINTS} waypoints, got {len(offsets)}')
    return name, offsets


class Mission:
    def __init__(self, offsets, info):
        self.offsets = offsets
        self.waypoints = []
        self.index = 0                  # поточна точка
        self.segment_started_at = None  # перший шлях до поточної точки
        self.last_position = None
        self.data = {'info': info, 'status': 'running', 'reason': '', 'times': {},
                     'segments': {}, 'flown_m': 0.0, 'plans': 0, 'planning_time_ms_total': 0.0,
                     'expanded_cells_total': 0, 'blockages': 0, 'critical_stops': 0,
                     'stop_durations': [], 'lidar_min_m': math.inf}

    def set_start(self, start):
        self.waypoints = [(start[0] - dx, start[1] - dy) for dx, dy in self.offsets]

    @property
    def finished(self):
        return self.index >= len(self.waypoints)

    @property
    def goal(self):
        return self.waypoints[self.index]

    @property
    def label(self):
        return f'P{self.index + 1}'

    def mark(self, name, now):
        """Перша позначка часу з такою назвою (takeoff_start, route_start, ...)."""
        self.data['times'].setdefault(name, now)

    def segment(self):
        return self.data['segments'].setdefault(self.label, {'first_plan': None, 'plans': 0})

    def start_segment(self, now):
        if self.segment_started_at is None:
            self.segment_started_at = now

    def on_plan(self, metrics, ok):
        """Кожна побудова шляху; для сегмента зберігається перший успішний план."""
        self.data['plans'] += 1
        self.data['planning_time_ms_total'] += metrics.planning_time_ms
        self.data['expanded_cells_total'] += metrics.expanded_cells
        segment = self.segment()
        segment['plans'] += 1
        if ok and segment['first_plan'] is None:
            segment['first_plan'] = vars(metrics).copy()

    def on_position(self, position):
        if self.last_position is not None:
            self.data['flown_m'] += math.dist(self.last_position, position)
        self.last_position = tuple(position)

    def on_lidar(self, distance):
        self.data['lidar_min_m'] = min(self.data['lidar_min_m'], distance)

    def reached(self, position, now):
        """Фіксує поточну точку і переходить до наступної: (мітка, ціль, похибка, час, с)."""
        label, target = self.label, self.goal
        error = math.dist(position, target)
        seconds = now - (self.segment_started_at if self.segment_started_at is not None else now)
        self.segment().update(error_m=error, actual=tuple(position), segment_time_s=seconds)
        self.index += 1
        self.segment_started_at = None
        return label, target, error, seconds

    def summary(self):
        d = self.data
        e = [s['error_m'] for s in d['segments'].values() if 'error_m' in s]
        errors = f'max error {max(e):.3f} m, mean {sum(e) / len(e):.3f} m; ' if e else ''
        return (f'{len(e)}/{len(self.waypoints)} waypoints, {errors}'
                f"{d['plans']} plans, {d['blockages']} blockages "
                f"({d['critical_stops']} by critical distance), "
                f"stops {len(d['stop_durations'])} / {sum(d['stop_durations']):.1f} s, "
                f"min LiDAR distance {d['lidar_min_m']:.2f} m")

    def save(self, path, status, reason=''):
        data = dict(self.data, status=status, reason=reason)
        if not math.isfinite(data['lidar_min_m']):
            data['lidar_min_m'] = None      # JSON не має inf
        with open(path, 'w') as stream:
            json.dump(data, stream, indent=1)
