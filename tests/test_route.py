"""Тести завантаження маршруту і переходу до абсолютних координат (формули 3-4)."""
import os

import pytest

from fpv_coursework.mission.route import Route, load_route, route_from_dict

ROUTE_FILE = os.path.join(os.path.dirname(__file__), '..', 'src', 'fpv_coursework',
                          'config', 'route_r03.yaml')
R03 = ((4.6, 1.4), (7.0, 0.5), (8.2, -0.1), (6.4, -1.4), (4.6, -0.4))


def test_load_r03_from_config():
    route = load_route(ROUTE_FILE)
    assert route.name == 'R03'
    assert route.offsets == R03
    assert len(route) == 5


def test_absolute_points_formula():
    route = Route('R', ((4.6, 1.4), (-1.0, 0.0)))
    points = route.absolute((10.0, 2.0))
    assert points[0] == pytest.approx((5.4, 0.6))
    assert points[1] == pytest.approx((11.0, 2.0))


def test_absolute_from_zero_start_is_negated_offsets():
    route = load_route(ROUTE_FILE)
    for (x, y), (dx, dy) in zip(route.absolute((0.0, 0.0)), R03):
        assert (x, y) == pytest.approx((-dx, -dy))


def make(waypoints, name='T'):
    return {'route': {'name': name, 'waypoints': waypoints}}


@pytest.mark.parametrize('data,match', [
    ({}, "'route' section"),
    (None, "'route' section"),
    (make('1,2'), 'must be a list'),
    (make([[1, 2], [3, 4], [5, 6]]), 'at least 4'),
    (make([[1, 2], [3], [5, 6], [7, 8]]), 'waypoint 2'),
    (make([[1, 2], [3, 'x'], [5, 6], [7, 8]]), 'not numeric'),
    (make([[1, 2], [3, float('nan')], [5, 6], [7, 8]]), 'not finite'),
])
def test_invalid_routes(data, match):
    with pytest.raises(ValueError, match=match):
        route_from_dict(data)


def test_min_waypoints_configurable():
    route = route_from_dict(make([[1, 2]]), min_waypoints=1)
    assert route.offsets == ((1.0, 2.0),)
