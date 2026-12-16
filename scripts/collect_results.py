#!/usr/bin/env python3
"""
Зведення результатів польотів (experiments/runs/*.json) в один CSV.

    python3 scripts/collect_results.py [--out experiments/results.csv] [json ...]

Відстані до стін рахуються за еталонною моделлю світу (maze.sdf), тож видно,
чи мінімум за LiDAR - це стіна, чи перешкода.
"""
import argparse
import csv
import glob
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'fpv_coursework'))

from world_model import distance_to_walls, load_walls  # noqa: E402

DEFAULT_WORLD = os.path.expanduser(
    '~/ardu_ws/install/ardupilot_gz_gazebo/share/ardupilot_gz_gazebo/worlds/maze.sdf')
WAYPOINTS = ['P1', 'P2', 'P3', 'P4', 'P5']

COLUMNS = [
    'run', 'smoothing', 'status', 'reason',
    'planned_length_m', 'planned_unknown_cells', 'flown_m',
    'planning_time_ms_total', 'planning_time_ms_mean', 'plans',
    'expanded_cells_total', 'expanded_cells_first',
    'straight_moves', 'diagonal_moves', 'turns', 'path_vertices',
    'blockages', 'replans_after_blockage', 'stop_time_s',
    'route_time_s', 'mission_time_s',
    'lidar_min_m', 'lidar_min_x', 'lidar_min_y', 'lidar_min_point_to_wall_m',
    'trajectory_min_wall_m', 'trajectory_min_wall_x', 'trajectory_min_wall_y',
] + [f'error_{w}_m' for w in WAYPOINTS] + ['error_max_m', 'error_mean_m', 'reached']


def from_old_format(d):
    """JSON запусків до спрощення коду (segments - список з усіма планами) -> новий формат."""
    segs = {}
    plans = [p for s in d['segments'] for p in s['plans']]
    for s in d['segments']:
        ok = [p for p in s['plans'] if p['status'] == 'ok']
        segs[s['label']] = {'first_plan': ok[0] if ok else None, 'plans': len(s['plans'])}
        if s['reached']:
            segs[s['label']]['error_m'] = s['error_m']
    obst = d.get('obstacles') or {}
    d.update(segments=segs, plans=len(plans),
             planning_time_ms_total=sum(p['planning_time_ms'] for p in plans),
             expanded_cells_total=sum(p['expanded_cells'] for p in plans),
             blockages=obst.get('blockages', 0), stop_durations=obst.get('stop_durations', []))
    return d


def row_from_run(path, walls):
    with open(path) as f:
        d = json.load(f)
    if isinstance(d['segments'], list):
        d = from_old_format(d)
    segs = d['segments']
    # План на початку кожного сегмента (від попередньої точки): саме його
    # формує алгоритм зі згладжуванням; пізніші плани - уточнення залишку шляху
    first = [s['first_plan'] for s in segs.values() if s['first_plan']]
    times = d['times']
    errors = {label: s['error_m'] for label, s in segs.items() if 'error_m' in s}

    def span(a, b):
        return round(times[b] - times[a], 2) if a in times and b in times else ''

    row = {
        'run': os.path.splitext(os.path.basename(path))[0],
        'smoothing': d['info'].get('smoothing', ''),
        'status': d['status'],
        'reason': d['reason'],
        'planned_length_m': round(sum(p['path_length_m'] for p in first), 3),
        'planned_unknown_cells': sum(p['unknown_cells_on_path'] for p in first),
        'flown_m': round(d['flown_m'], 3),
        'planning_time_ms_total': round(d['planning_time_ms_total'], 1),
        'planning_time_ms_mean': round(d['planning_time_ms_total'] / max(d['plans'], 1), 1),
        'plans': d['plans'],
        'expanded_cells_total': d['expanded_cells_total'],
        'expanded_cells_first': sum(p['expanded_cells'] for p in first),
        'straight_moves': sum(p['straight_moves'] for p in first),
        'diagonal_moves': sum(p['diagonal_moves'] for p in first),
        'turns': sum(p['turns'] for p in first),
        'path_vertices': sum(p['waypoints'] for p in first),
        'blockages': d['blockages'],
        'replans_after_blockage': len(d['stop_durations']),
        'stop_time_s': round(sum(d['stop_durations']), 2),
        'route_time_s': span('route_start', 'route_end'),
        'mission_time_s': span('takeoff_start', 'landed'),
        'lidar_min_m': round(d['lidar_min_m'], 3) if d['lidar_min_m'] is not None else '',
        'reached': len(errors),
    }
    if d['lidar_min_point']:
        x, y = d['lidar_min_point']
        row.update(lidar_min_x=round(x, 2), lidar_min_y=round(y, 2),
                   lidar_min_point_to_wall_m=round(distance_to_walls(walls, x, y), 3))
    if d['trajectory']:
        dist, x, y = min((distance_to_walls(walls, x, y), x, y)
                         for _, x, y in d['trajectory'])
        row.update(trajectory_min_wall_m=round(dist, 3), trajectory_min_wall_x=round(x, 2),
                   trajectory_min_wall_y=round(y, 2))
    for w in WAYPOINTS:
        row[f'error_{w}_m'] = round(errors[w], 3) if w in errors else ''
    if errors:
        row['error_max_m'] = round(max(errors.values()), 3)
        row['error_mean_m'] = round(sum(errors.values()) / len(errors), 3)
    return row


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('files', nargs='*')
    parser.add_argument('--out', default=os.path.join(ROOT, 'experiments', 'results.csv'))
    parser.add_argument('--world', default=DEFAULT_WORLD)
    args = parser.parse_args()
    files = args.files or sorted(glob.glob(os.path.join(ROOT, 'experiments', 'runs', '*.json')))
    if not files:
        sys.exit('немає файлів результатів')
    with open(args.world) as f:
        walls = load_walls(f.read())
    rows = [row_from_run(p, walls) for p in files]
    with open(args.out, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=COLUMNS)
        writer.writeheader()
        writer.writerows(rows)
    print(f'{len(rows)} польотів -> {args.out}')
    for r in rows:
        print(f"  {r['run']}: {r['smoothing']}, {r['status']}, план {r['planned_length_m']} м, "
              f"пролетів {r['flown_m']} м, повороти {r['turns']}, маршрут {r['route_time_s']} с, "
              f"LiDAR мін {r['lidar_min_m']} м (точка до стіни "
              f"{r.get('lidar_min_point_to_wall_m', '')} м), траєкторія до стін мін "
              f"{r.get('trajectory_min_wall_m', '')} м")


if __name__ == '__main__':
    main()
