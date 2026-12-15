"""Тести запису результатів польоту."""
import json
import math
from types import SimpleNamespace

import pytest

from fpv_coursework.mission.recorder import MissionRecorder


def metrics(length):
    return SimpleNamespace(path_length_m=length, raw_path_length_m=length + 1,
                           planning_time_ms=5.0, expanded_cells=10, straight_moves=4,
                           diagonal_moves=0, turns=1, unknown_cells_on_path=0, waypoints=3)


def test_segments_trajectory_and_lidar(tmp_path):
    r = MissionRecorder({'smoothing': 'none'})
    r.mark('route_start', 1.0)
    r.mark('route_start', 5.0)  # перша позначка не перезаписується
    r.start_segment('P1', (2.0, 0.0))
    r.on_plan('P1', 1.0, metrics(2.0))
    r.on_plan('P1', 2.0, None, 'no_path', after_blockage=True)
    for t, x in [(1.0, 0.0), (2.0, 1.0), (3.0, 2.0)]:
        r.on_position(t, (x, 0.0))
    r.on_lidar(1.5, (0.0, 1.5), (0.0, 0.0))
    r.on_lidar(0.9, (2.0, 0.9), (2.0, 0.0))
    r.on_lidar(1.2, (2.0, 1.2), (2.0, 0.0))
    r.on_waypoint('P1', (1.95, 0.0), 0.05, 2.0)
    r.start_segment('P2', (2.0, 2.0))
    r.on_position(4.0, (2.0, 1.0))
    r.finish('success', obstacles={'plans': 2})
    d = r.to_dict()
    assert d['times']['route_start'] == 1.0
    assert d['flown_m'] == pytest.approx(3.0)
    assert [s['flown_m'] for s in d['segments']] == pytest.approx([2.0, 1.0])
    p1 = d['segments'][0]
    assert p1['reached'] and p1['error_m'] == 0.05
    assert [p['status'] for p in p1['plans']] == ['ok', 'no_path']
    assert p1['plans'][0]['path_length_m'] == 2.0 and p1['plans'][1]['after_blockage']
    assert d['lidar_min_m'] == 0.9 and d['lidar_min_point'] == [2.0, 0.9]
    path = tmp_path / 'run.json'
    r.save(str(path))
    assert json.loads(path.read_text())['status'] == 'success'


def test_infinite_values_become_null():
    r = MissionRecorder({})
    d = r.to_dict()
    assert d['lidar_min_m'] is None
    json.dumps(d)
    assert math.isinf(r.lidar_min_m)
