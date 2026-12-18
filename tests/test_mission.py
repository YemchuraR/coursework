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
    assert name == 'R03' and mission.waypoints[0] == pytest.approx((-2.6, 3.1))


@pytest.mark.parametrize('text, ok', [
    ('route: {waypoints: [[1, 0], [2, 0], [3, 0], [4, 0]]}', True),     # 4 точки - межа
    ('route: {waypoints: [[1, 2], [3, 4], [5, 6]]}', False),
    ('route: {waypoints: [[.nan, 1], [1, 2], [1, 2], [1, 2]]}', False),
])
def test_route_file_checks(tmp_path, text, ok):
    path = tmp_path / 'route.yaml'
    path.write_text(text)
    if ok:
        assert load_route(path) == ('unnamed', SQUARE)
    else:
        with pytest.raises(ValueError):
            load_route(path)


def test_waypoints_errors_and_saved_metrics(tmp_path):
    mission = Mission(SQUARE, {})
    mission.set_start((0.0, 0.0))
    mission.on_plan(Metrics(expanded_cells=5), True)
    for xy in ((0.0, 0.0), (3.0, 4.0)):
        mission.on_position(xy)
        mission.on_lidar(sum(xy) / 7 + 0.5, xy)     # мінімум 0,5 м у (0; 0)
    assert mission.reached((-1.0, 0.1), 4.0)[:3] == ('P1', (-1.0, 0.0), pytest.approx(0.1))
    while not mission.finished:
        mission.reached(mission.goal, 6.0)
    assert mission.summary().startswith('4/4 waypoints, max error 0.100')
    assert mission.summary().endswith('0.50 m at (0.00; 0.00) on the way to P1')
    mission.data['lidar_min_m'] = float('inf')      # без даних LiDAR - null у JSON
    mission.save(tmp_path / 'run.json', 'aborted', 'no path')
    data = json.loads((tmp_path / 'run.json').read_text())
    assert data['flown_m'] == 5.0 and data['lidar_min_m'] is None and data['reason'] == 'no path'
