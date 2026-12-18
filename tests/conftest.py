"""Тести без симулятора: пакет із src/, допоміжні карта, параметри і скан."""
import math
import os
import sys
from types import SimpleNamespace as NS

import numpy as np

PACKAGE = os.path.join(os.path.dirname(__file__), '..', 'src', 'fpv_coursework')
CONFIG = os.path.join(PACKAGE, 'config', '')
sys.path.insert(0, PACKAGE)
VALUES = {'.': 0, '#': 100, '?': -1}


def map_msg(rows, resolution=1.0, origin=(0.0, 0.0)):
    """OccupancyGrid з рядків (верхній - найбільше y): '.' вільна, '#' зайнята, '?' невідома."""
    data = np.flipud(np.array([[VALUES[c] for c in row] for row in rows]))
    info = NS(resolution=resolution, width=data.shape[1], height=data.shape[0],
              origin=NS(position=NS(x=origin[0], y=origin[1])))
    return NS(info=info, data=data.ravel().tolist(), rows=rows)


def params(**changes):
    p = dict(neighbors=4, heuristic='manhattan', heuristic_weight=1.0, safety_margin=0.0,
             unknown_cost=3.0, occupied_threshold=65, map_padding=0.0, smoothing='until_stable',
             max_speed=0.7, speed_gain=0.8, waypoint_tolerance=0.2, lookahead_distance=0.3,
             corner_speed=0.3, corner_radius=0.5, blocking_distance=0.3, blockage_lookahead=5.0,
             blockage_min_points=3)
    p.update(changes)
    return NS(**p)


def scan(position, obstacles, rays=360):
    """LaserScan з точок перешкод: кожен промінь - найближча точка у своєму секторі."""
    ranges = np.full(rays, np.inf)
    rel = np.asarray(obstacles, dtype=float).reshape(-1, 2) - position[:2]
    for d, a in zip(np.hypot(*rel.T), np.arctan2(rel[:, 1], rel[:, 0])):
        i = int(round((a + math.pi) / (2 * math.pi) * rays)) % rays
        ranges[i] = min(ranges[i], d)
    return NS(ranges=ranges.tolist(), angle_min=-math.pi, angle_increment=2 * math.pi / rays,
              range_min=0.08, range_max=10.0, header=NS(frame_id='base_scan'))
