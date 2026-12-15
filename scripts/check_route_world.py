#!/usr/bin/env python3
"""
Перевірка маршруту на еталонній карті стін зі світу Gazebo (без SLAM).

Для заданого старту: відстань кожної точки до стін і шлях S->P1->...->P5
планувальником з mission_params.yaml на повністю відомій карті.

    python3 scripts/check_route_world.py [x0 y0] [--world maze.sdf]
        [--obstacle X Y [R]] ...   # перешкоди spawn_obstacle.sh (циліндр, R=0.3)
"""
import argparse
import os
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'fpv_coursework'))

from fpv_coursework.mapping.sdf_world import Circle, distance_to_walls, load_walls, world_map  # noqa
from fpv_coursework.mission.route import load_route  # noqa
from fpv_coursework.planning.map_planner import MapPathPlanner, MapPlanningConfig  # noqa
from fpv_coursework.planning.registry import create_planner  # noqa

DEFAULT_WORLD = os.path.expanduser(
    '~/ardu_ws/install/ardupilot_gz_gazebo/share/ardupilot_gz_gazebo/worlds/maze.sdf')
CONFIG = os.path.join(ROOT, 'src', 'fpv_coursework', 'config')


def planner_from_yaml():
    with open(os.path.join(CONFIG, 'mission_params.yaml')) as f:
        p = yaml.safe_load(f)['/**']['ros__parameters']
    planner = create_planner(p['planner']['algorithm'], neighbors=p['planner']['neighbors'],
                             heuristic=p['planner']['heuristic'],
                             heuristic_weight=p['planner']['heuristic_weight'])
    config = MapPlanningConfig(safety_margin=p['safety_margin'], unknown_cost=p['unknown_cost'],
                               occupied_threshold=p['occupied_threshold'],
                               smoothing=p['smoothing'], map_padding=p['map_padding'])
    return MapPathPlanner(planner, config), config.safety_margin


def check(start, world_file, verbose=True, obstacles=()):
    """Повертає True, якщо всі точки далі за відступ і всі сегменти мають шлях."""
    with open(world_file) as f:
        walls = load_walls(f.read()) + [Circle(*o) for o in obstacles]
    route = load_route(os.path.join(CONFIG, 'route_r03.yaml'))
    planner, margin = planner_from_yaml()
    wmap = world_map(walls, (-11.0, -11.0, 11.0, 11.0))
    points = [tuple(start)] + route.absolute(start)
    ok = True
    total = 0.0
    log = print if verbose else (lambda *a: None)
    log(f'Світ {os.path.basename(world_file)}: {len(walls)} стін і перешкод; '
        f'старт ({start[0]:.2f}; '
        f'{start[1]:.2f}); {planner.planner.name}, відступ {margin} м')
    log('| Точка | x | y | до стіни, м | шлях від попередньої, м | повороти | невідомих |')
    log('|---|---|---|---|---|---|---|')
    for i, (x, y) in enumerate(points):
        d = distance_to_walls(walls, x, y)
        label = 'S' if i == 0 else f'P{i}'
        cells = ''
        if i > 0:
            r = planner.plan_on_map(wmap, points[i - 1], (x, y))
            if r.ok:
                m = r.metrics
                total += m.path_length_m
                cells = f'{m.path_length_m:.2f} | {m.turns} | {m.unknown_cells_on_path}'
                ok &= m.unknown_cells_on_path == 0
            else:
                cells = f'НЕМАЄ: {r.status.name} | - | -'
                ok = False
        else:
            cells = '- | - | -'
        ok &= d >= margin
        log(f'| {label} | {x:.2f} | {y:.2f} | {d:.2f} | {cells} |')
    log(f'Загальна довжина: {total:.2f} м. Результат: {"OK" if ok else "НЕ ПРОЙДЕНО"}')
    return ok


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('start', nargs='*', type=float, default=[2.0, 4.5])
    parser.add_argument('--world', default=DEFAULT_WORLD)
    parser.add_argument('--obstacle', nargs='+', type=float, action='append', default=[],
                        metavar='X Y [R]', help='циліндр-перешкода (R типово 0.3 м)')
    args = parser.parse_args()
    if len(args.start) != 2:
        parser.error('start: x0 y0')
    obstacles = []
    for o in args.obstacle:
        if len(o) not in (2, 3):
            parser.error('--obstacle X Y [R]')
        obstacles.append((o[0], o[1], o[2] if len(o) == 3 else 0.3))
    sys.exit(0 if check(args.start, args.world, obstacles=obstacles) else 1)


if __name__ == '__main__':
    main()
