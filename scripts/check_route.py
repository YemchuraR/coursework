#!/usr/bin/env python3
"""
Перевірка маршруту R03 на еталонній карті стін зі світу Gazebo (без SLAM і симуляції).

Відстань кожної точки до стін і шлях S -> P1 -> ... -> P5 планувальником вузла
з параметрами mission_params.yaml; --obstacle - циліндр spawn_obstacle.sh.
    python3 scripts/check_route.py [x0 y0] [--obstacle X Y [R=0.3]] ...
"""
import argparse
import math
import os
import sys
from types import SimpleNamespace as NS
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(ROOT, 'src', 'fpv_coursework', 'config')
sys.path.insert(0, os.path.join(ROOT, 'src', 'fpv_coursework'))
from fpv_coursework.mission import load_route, Mission  # noqa: E402
from fpv_coursework.planner import plan  # noqa: E402

WORLD = os.path.expanduser(os.environ.get('ARDU_WS', '~/ardu_ws') + '/install/ardupilot_gz_gazebo'
                           '/share/ardupilot_gz_gazebo/worlds/maze.sdf')


def pose(element, parent=(0.0, 0.0, 0.0)):
    """(x, y, yaw) елемента SDF у кадрі світу; кути - у градусах, якщо degrees="true"."""
    tag = element.find('pose')
    v = [float(t) for t in (tag.text.split() if tag is not None and tag.text else [])] + [0.0] * 6
    yaw = math.radians(v[5]) if tag is not None and tag.get('degrees') == 'true' else v[5]
    c, s = math.cos(parent[2]), math.sin(parent[2])
    return parent[0] + c * v[0] - s * v[1], parent[1] + s * v[0] + c * v[1], parent[2] + yaw


def walls(sdf_file):
    """Бокси-колізії (x, y, yaw, розмір x, розмір y); підлогу (> 50 м) пропущено."""
    boxes = []
    for model in ET.parse(sdf_file).iter('model'):
        for link in model.findall('link'):
            for col in link.findall('collision'):
                size = col.find('geometry/box/size')
                sx, sy = (float(v) for v in size.text.split()[:2]) if size is not None else (99, 0)
                if max(sx, sy) <= 50.0:
                    boxes.append(pose(col, pose(link, pose(model))) + (sx, sy))
    return boxes


def distance(shape, px, py):
    """Відстань від точок до боксу (x, y, yaw, sx, sy) або циліндра (x, y, R)."""
    if len(shape) == 3:
        return np.maximum(np.hypot(px - shape[0], py - shape[1]) - shape[2], 0.0)
    x, y, yaw, sx, sy = shape
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y)
    return np.hypot(np.maximum(np.abs(lx) - sx / 2, 0.0), np.maximum(np.abs(ly) - sy / 2, 0.0))


def world_map(shapes, res=0.05, lo=-11.0, size=440):
    """OccupancyGrid: клітинка зайнята, якщо стіна ближче половини клітинки від центру."""
    px, py = np.meshgrid(lo + (np.arange(size) + 0.5) * res, lo + (np.arange(size) + 0.5) * res)
    near = np.min([distance(w, px, py) for w in shapes], axis=0) <= res / 2
    info = NS(resolution=res, width=size, height=size, origin=NS(position=NS(x=lo, y=lo)))
    return NS(info=info, data=np.where(near, 100, 0).ravel().tolist())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('start', nargs='*', type=float, default=[2.0, 4.5])
    parser.add_argument('--world', default=WORLD)
    parser.add_argument('--obstacle', nargs='+', type=float, action='append', default=[])
    args = parser.parse_args()
    with open(os.path.join(CONFIG, 'mission_params.yaml')) as f:
        p = yaml.safe_load(f)['/**']['ros__parameters']
    cfg = NS(**p, **p['planner'])
    shapes = walls(args.world) + [tuple(o[:3]) + (0.3,) * (len(o) == 2) for o in args.obstacle]
    mission = Mission(load_route(os.path.join(CONFIG, 'route_r03.yaml'))[1], {})
    mission.set_start(args.start)
    points, wmap, ok, total = [tuple(args.start)] + mission.waypoints, world_map(shapes), True, 0.0
    print(f'Старт ({points[0][0]:.2f}; {points[0][1]:.2f}), {len(shapes)} стін і перешкод, '
          f'відступ {cfg.safety_margin} м\n| Точка | x | y | до стіни, м | шлях, м | повороти |')
    for i, (x, y) in enumerate(points):
        wall = min(float(distance(w, x, y)) for w in shapes)
        row = '- | -'
        if i > 0:
            path, m, error = plan(wmap, points[i - 1], (x, y), cfg)
            row = f'{m.path_length_m:.2f} | {m.turns}' if path else f'НЕМАЄ: {error} | -'
            ok &= path is not None and m.unknown_cells_on_path == 0
            total += m.path_length_m if path else 0.0
        ok &= wall >= cfg.safety_margin
        print(f"| {'P%d' % i if i else 'S'} | {x:.2f} | {y:.2f} | {wall:.2f} | {row} |")
    print(f'Загальна довжина: {total:.2f} м. Результат: {"OK" if ok else "НЕ ПРОЙДЕНО"}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
