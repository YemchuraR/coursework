"""Тести запису результатів польоту (JSON для collect_results.py)."""
import json

import pytest

from fpv_coursework.mission.mission_manager import WaypointResult
from fpv_coursework.mission.recorder import MissionRecorder
from fpv_coursework.planning.planner import PlanMetrics, PlanResult


def plan(status='ok', length=2.0):
    return PlanResult(status, '', metrics=PlanMetrics(planning_time_ms=5.0, expanded_cells=10,
                                                      path_length_m=length))


def test_segments_trajectory_and_lidar(tmp_path):
    r = MissionRecorder({'smoothing': 'none'})
    r.mark('route_start', 1.0)
    r.mark('route_start', 5.0)  # перша позначка не перезаписується
    r.on_plan('P1', plan('no_path'))
    r.on_plan('P1', plan(length=2.0))
    r.on_plan('P1', plan(length=1.0))  # уточнення: перший план не змінюється
    for t, x in [(1.0, 0.0), (2.0, 1.0), (3.0, 2.0)]:
        r.on_position(t, (x, 0.0))
    r.on_lidar(1.5, (0.0, 1.5))
    r.on_lidar(0.9, (2.0, 0.9))
    r.on_lidar(1.2, (2.0, 1.2))
    r.on_waypoint(WaypointResult('P1', (2.0, 0.0), (1.95, 0.0), 0.05, 2.0))
    d = r.data
    assert d['times']['route_start'] == 1.0
    assert d['flown_m'] == pytest.approx(2.0)
    assert d['plans'] == 3 and d['expanded_cells_total'] == 30
    p1 = d['segments']['P1']
    assert p1['plans'] == 3 and p1['first_plan']['path_length_m'] == 2.0
    assert p1['error_m'] == 0.05
    assert d['lidar_min_m'] == 0.9 and d['lidar_min_point'] == (2.0, 0.9)
    path = tmp_path / 'run.json'
    r.save(str(path), 'success')
    saved = json.loads(path.read_text())
    assert saved['status'] == 'success' and saved['lidar_min_point'] == [2.0, 0.9]


def test_infinite_lidar_minimum_saved_as_null(tmp_path):
    r = MissionRecorder({})
    path = tmp_path / 'run.json'
    r.save(str(path), 'aborted', 'no LiDAR')
    saved = json.loads(path.read_text())
    assert saved['lidar_min_m'] is None and saved['reason'] == 'no LiDAR'


def test_summary_counts_stops():
    r = MissionRecorder({})
    r.data.update(plans=4, blockages=2, critical_stops=1, stop_durations=[1.0, 2.0])
    r.on_lidar(0.43, (0.0, 0.0))
    assert r.summary() == ('4 plans, 2 blockages (1 by critical distance), '
                           'stops 2 / 3.0 s, min LiDAR distance 0.43 m')
