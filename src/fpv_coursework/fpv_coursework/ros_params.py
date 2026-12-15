"""Спільні параметри планування для вузлів (секція '/**' у mission_params.yaml)."""
import os

from ament_index_python.packages import get_package_share_directory

from .mission.route import load_route, Route
from .planning.map_planner import MapPathPlanner, MapPlanningConfig
from .planning.registry import create_planner


def declare_route(node) -> Route:
    default_route = os.path.join(
        get_package_share_directory('fpv_coursework'), 'config', 'route_r03.yaml')
    route_file = node.declare_parameter('route_file', default_route).value
    route = load_route(route_file)
    node.get_logger().info(f'Route {route.name}: {len(route)} waypoints from {route_file}')
    return route


def declare_map_planner(node) -> MapPathPlanner:
    p = node.declare_parameter
    planner = create_planner(
        p('planner.algorithm', 'astar').value,
        neighbors=p('planner.neighbors', 4).value,
        heuristic=p('planner.heuristic', 'manhattan').value,
        heuristic_weight=p('planner.heuristic_weight', 1.0).value,
    )
    config = MapPlanningConfig(
        safety_margin=p('safety_margin', 0.5).value,
        unknown_cost=p('unknown_cost', 3.0).value,
        occupied_threshold=p('occupied_threshold', 65).value,
        smoothing=p('smoothing', 'until_stable').value,
        map_padding=p('map_padding', 1.0).value,
    )
    node.get_logger().info(
        f'Planner {planner.name}, safety margin {config.safety_margin:.2f} m, '
        f'unknown cost {config.unknown_cost:g}, smoothing {config.smoothing}')
    return MapPathPlanner(planner, config)
