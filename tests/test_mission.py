"""Маршрут з YAML (FR-4), точки і похибка (формули 3-4, 8), метрики польоту в JSON."""
import json

import pytest

from conftest import CONFIG
from fpv_coursework.mission import load_route, Mission
from fpv_coursework.planner import Metrics

SQUARE = [(1.0, 0.0), (2.0, 0.0), (3.0, 0.0), (4.0, 0.0)]


def test_route_r03_absolute_points():
    name, offsets = load_route(CONFIG + 'route_r03.yaml')
    mission = Mission(offsets, {})
    mission.set_start((2.0, 4.5))
    assert name == 'R03' and len(offsets) == 5
    assert mission.waypoints[0] == pytest.approx((-2.6, 3.1))   # x0 - dx, y0 - dy


@pytest.mark.parametrize('text', [
    'route: {waypoints: [[1, 2], [3, 4], [5, 6]]}',               # 3 точки < 4
    'route: {waypoints: [[1, a], [1, 2], [1, 2], [1, 2]]}',
    'route: {waypoints: [[.nan, 1], [1, 2], [1, 2], [1, 2]]}',
    'route: {name: R}', '[]',
])
def test_invalid_route_file(tmp_path, text):
    path = tmp_path / 'route.yaml'
    path.write_text(text)
    with pytest.raises(ValueError):
        load_route(path)


def test_four_waypoints_are_enough(tmp_path):
    path = tmp_path / 'route.yaml'
    path.write_text('route: {waypoints: [[1, 0], [2, 0], [3, 0], [4, 0]]}')
    assert load_route(path) == ('unnamed', SQUARE)


def test_waypoints_errors_and_saved_metrics(tmp_path):
    mission = Mission(SQUARE, {'smoothing': 'none'})
    mission.set_start((0.0, 0.0))
    mission.mark('route_start', 0.0)
    mission.mark('route_start', 5.0)                  # лишається перша позначка
    mission.start_segment(1.0)
    mission.on_plan(Metrics(planning_time_ms=2.0, expanded_cells=5), True)
    mission.on_plan(Metrics(expanded_cells=7), False)
    mission.on_position((0.0, 0.0))
    mission.on_position((3.0, 4.0))
    mission.on_lidar(0.8, (0.0, 0.0))
    mission.on_lidar(0.5, (2.5, 3.5))                 # мінімум: де і на якому сегменті
    mission.on_lidar(0.9, (3.0, 4.0))
    assert mission.reached((-1.0, 0.1), 4.0) == ('P1', (-1.0, 0.0), pytest.approx(0.1), 3.0)
    assert mission.label == 'P2' and not mission.finished
    for _ in range(3):
        mission.reached(mission.goal, 6.0)
    summary = mission.summary()
    assert mission.finished and summary.startswith('4/4 waypoints, max error 0.100 m')
    assert summary.endswith('min LiDAR distance 0.50 m at (2.50; 3.50) on the way to P1')
    mission.save(tmp_path / 'run.json', 'success')
    data = json.loads((tmp_path / 'run.json').read_text())
    assert data['status'] == 'success' and data['times']['route_start'] == 0.0
    assert data['flown_m'] == 5.0 and data['plans'] == 2 and data['expanded_cells_total'] == 12
    assert data['segments']['P1']['first_plan']['expanded_cells'] == 5
    assert data['segments']['P1']['plans'] == 2 and data['lidar_min_m'] == 0.5
    assert data['lidar_min_position'] == [2.5, 3.5] and data['lidar_min_segment'] == 'P1'


def test_aborted_mission_without_lidar_data(tmp_path):
    mission = Mission(SQUARE, {})
    assert mission.summary().startswith('0/0 waypoints, 0 plans')
    assert mission.summary().endswith('min LiDAR distance inf m')
    mission.save(tmp_path / 'run.json', 'aborted', 'no path')
    data = json.loads((tmp_path / 'run.json').read_text())
    assert data['reason'] == 'no path' and data['lidar_min_m'] is None
