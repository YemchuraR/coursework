#!/usr/bin/env python3
"""
Таблиця і графік Т5 (вплив згладжування) з experiments/results.csv.

    python3 scripts/analyze_experiments.py [--csv experiments/results.csv]

Пише docs/t5_table.md (середнє ± ст. відхилення по режимах + еталон на повній
карті стін) і docs/t5_smoothing.png (малі множини: одна метрика - одна панель).
"""
import argparse
import csv
from dataclasses import replace
import math
import os
import statistics
import sys

import warnings

import matplotlib
warnings.filterwarnings('ignore', message='Unable to import Axes3D')
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'fpv_coursework'))

import check_route_world as crw  # noqa: E402
from fpv_coursework.mapping.sdf_world import load_walls, world_map  # noqa: E402
from fpv_coursework.mission.route import load_route  # noqa: E402

MODES = ['none', 'one_pass', 'until_stable']
LABELS = {'none': 'none', 'one_pass': 'one_pass', 'until_stable': 'until_stable\n(базовий)'}
START = (2.0, 4.5)

# Палітра (references/palette.md навички dataviz): слот 1 і текстові тони
BAR, DOT = '#257de0', '#1757ac'
TEXT, TEXT2, GRID = '#191919', '#666666', '#e6e6e6'

METRICS = [  # колонка CSV, підпис, формат
    ('planned_length_m', 'Довжина шляху (план на старті сегментів), м', '{:.2f}'),
    ('planned_unknown_cells', 'Невідомих клітин на плані', '{:.0f}'),
    ('turns', 'Повороти шляху', '{:.1f}'),
    ('path_vertices', 'Вершин шляху', '{:.1f}'),
    ('flown_m', 'Фактично пролетів, м', '{:.2f}'),
    ('route_time_s', 'Тривалість маршруту, с', '{:.1f}'),
    ('mission_time_s', 'Тривалість місії, с', '{:.1f}'),
    ('planning_time_ms_total', 'Час планування (сумарно), мс', '{:.0f}'),
    ('planning_time_ms_mean', 'Час одного планування, мс', '{:.1f}'),
    ('plans', 'Побудов шляху', '{:.1f}'),
    ('expanded_cells_first', 'Розгорнуто клітин (плани на старті сегментів)', '{:.0f}'),
    ('expanded_cells_total', 'Розгорнуто клітин (усі плани)', '{:.0f}'),
    ('straight_moves', 'Переходів гориз./верт. (сирий шлях)', '{:.0f}'),
    ('diagonal_moves', 'Діагональних переходів', '{:.0f}'),
    ('blockages', 'Блокувань (перебудов)', '{:.1f}'),
    ('error_max_m', 'Похибка макс., м', '{:.3f}'),
    ('error_mean_m', 'Похибка сер., м', '{:.3f}'),
    ('lidar_min_m', 'Мін. відстань за LiDAR, м', '{:.2f}'),
    ('trajectory_min_wall_m', 'Мін. відстань траєкторії до стін, м', '{:.2f}'),
]
PLOTTED = ['planned_length_m', 'turns', 'flown_m', 'route_time_s',
           'planning_time_ms_total', 'expanded_cells_first']


def load_rows(path):
    with open(path) as f:
        return [r for r in csv.DictReader(f) if r['status'] == 'success']


def values(rows, mode, column):
    out = []
    for r in rows:
        if r['smoothing'] == mode and r[column] not in ('', None):
            out.append(float(r[column]))
    return out


def mean_std(vals, fmt):
    if not vals:
        return '-'
    if len(vals) == 1:
        return fmt.format(vals[0])
    return f'{fmt.format(statistics.mean(vals))} ± {fmt.format(statistics.stdev(vals))}'


def reference():
    """Еталон: той самий планувальник на повній карті стін, S -> P1 -> ... -> P5."""
    with open(crw.DEFAULT_WORLD) as f:
        walls = load_walls(f.read())
    wmap = world_map(walls, (-11.0, -11.0, 11.0, 11.0))
    route = load_route(os.path.join(crw.CONFIG, 'route_r03.yaml'))
    points = [START] + route.absolute(START)
    base, _ = crw.planner_from_yaml()
    out = {}
    for mode in MODES:
        planner = crw.MapPathPlanner(base.planner, replace(base.config, smoothing=mode))
        total = dict(length=0.0, turns=0, vertices=0, expanded=0, time_ms=0.0)
        for a, b in zip(points, points[1:]):
            m = planner.plan_on_map(wmap, a, b).metrics
            total['length'] += m.path_length_m
            total['turns'] += m.turns
            total['vertices'] += m.waypoints
            total['expanded'] += m.expanded_cells
            total['time_ms'] += m.planning_time_ms
        out[mode] = total
    return out


def write_table(rows, ref, path):
    counts = {m: len(values(rows, m, 'planned_length_m')) for m in MODES}
    head = '| Метрика | ' + ' | '.join(f'{m} (n={counts[m]})' for m in MODES) + ' |'
    lines = ['# Т5: вплив згладжування маршруту', '',
             'Згенеровано `scripts/analyze_experiments.py` з `experiments/results.csv`.',
             'Значення - середнє ± стандартне відхилення за успішними польотами',
             '(старт (2,0; 4,5), без перешкод, решта параметрів однакові).', '',
             '## Польоти', '', head, '|---|' + '---|' * len(MODES)]
    for column, label, fmt in METRICS:
        lines.append(f'| {label} | ' + ' | '.join(
            mean_std(values(rows, m, column), fmt) for m in MODES) + ' |')
    lines += ['', '## Еталон: повна карта стін (без SLAM, детерміновано)', '',
              '| Метрика | ' + ' | '.join(MODES) + ' |', '|---|' + '---|' * len(MODES)]
    for key, label, fmt in [('length', 'Довжина S-P5, м', '{:.2f}'),
                            ('turns', 'Повороти', '{}'), ('vertices', 'Вершин шляху', '{}'),
                            ('expanded', 'Розгорнуто клітин', '{}'),
                            ('time_ms', 'Час планування, мс', '{:.0f}')]:
        lines.append(f'| {label} | ' + ' | '.join(fmt.format(ref[m][key]) for m in MODES) + ' |')
    lines += ['', '## Окремі польоти', '',
              '| Політ | Режим | Довжина план, м | Пролетів, м | Повороти | Маршрут, с | '
              'Похибка макс., м | LiDAR мін., м | До стін мін., м |',
              '|---|---|---|---|---|---|---|---|---|']
    for r in sorted(rows, key=lambda r: (MODES.index(r['smoothing']), r['run'])):
        lines.append(f"| {r['run']} | {r['smoothing']} | {r['planned_length_m']} | "
                     f"{r['flown_m']} | {r['turns']} | {r['route_time_s']} | "
                     f"{r['error_max_m']} | {r['lidar_min_m']} | {r['trajectory_min_wall_m']} |")
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


def style(ax, title):
    ax.set_title(title, fontsize=10, color=TEXT, loc='left')
    ax.tick_params(axis='y', labelsize=8, colors=TEXT2)
    ax.grid(axis='y', color=GRID, linewidth=0.8, zorder=0)
    for side in ('top', 'right', 'left'):
        ax.spines[side].set_visible(False)
    ax.spines['bottom'].set_color(GRID)


def label_bars(ax, heights, fmt, tops=None):
    """Підпис значення над стовпцем (або над найвищою точкою польоту)."""
    for i, h in enumerate(heights):
        if not math.isnan(h):
            top = max(h, tops[i]) if tops else h
            ax.annotate(fmt.format(h), (i, top), xytext=(0, 6), textcoords='offset points',
                        ha='center', va='bottom', fontsize=8.5, color=TEXT)


def plot_reference(ref, path):
    """Еталон на повній карті: чистий ефект згладжування (без шуму SLAM)."""
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.6), dpi=150)
    x = list(range(len(MODES)))
    for ax, (key, title, fmt) in zip(axes, [
            ('length', 'Довжина маршруту S-P1-...-P5, м', '{:.2f}'),
            ('turns', 'Повороти', '{:.0f}'),
            ('vertices', 'Вершин шляху (команд-цілей)', '{:.0f}')]):
        heights = [ref[m][key] for m in MODES]
        ax.bar(x, heights, width=0.55, color=BAR, zorder=2)
        label_bars(ax, heights, fmt)
        ax.set_xticks(x, [LABELS[m] for m in MODES], fontsize=8.5, color=TEXT2)
        ax.set_ylim(0, max(heights) * 1.2)
        style(ax, title)
    fig.suptitle('Т5, еталон: той самий A* на повній карті стін (без SLAM, без польоту)',
                 fontsize=11, color=TEXT, x=0.01, ha='left')
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(path, facecolor='white')


def plot(rows, ref, path):
    labels = dict((c, label) for c, label, _ in METRICS)
    formats = dict((c, fmt) for c, _, fmt in METRICS)
    fig, axes = plt.subplots(2, 3, figsize=(12, 6.8), dpi=150)
    x = range(len(MODES))
    for ax, column in zip(axes.flat, PLOTTED):
        means, tops = [], []
        for i, mode in enumerate(MODES):
            vals = values(rows, mode, column)
            mean = statistics.mean(vals) if vals else math.nan
            means.append(mean)
            tops.append(max(vals) if vals else math.nan)
            # окремі польоти - точки поверх стовпця (видно розкид)
            ax.scatter([i] * len(vals), vals, s=22, color=DOT, zorder=3,
                       edgecolors='white', linewidths=1.2)
        ax.bar(x, means, width=0.55, color=BAR, alpha=0.85, zorder=2)
        label_bars(ax, means, formats[column], tops)
        ax.set_xticks(list(x), [LABELS[m] for m in MODES], fontsize=8.5, color=TEXT2)
        style(ax, labels[column])
        ax.set_ylim(0, max([t for t in tops if not math.isnan(t)] + [1]) * 1.25)
    n = {m: len(values(rows, m, 'planned_length_m')) for m in MODES}
    fig.suptitle('Т5: вплив згладжування маршруту (стовпець - середнє, точки - окремі польоти; '
                 f"n = {n['none']} / {n['one_pass']} / {n['until_stable']})",
                 fontsize=11, color=TEXT, x=0.01, ha='left')
    ref_text = ('Еталон на повній карті стін (довжина / повороти): ' + ', '.join(
        f"{m} {ref[m]['length']:.2f} м / {ref[m]['turns']}" for m in MODES))
    fig.text(0.01, 0.005, ref_text, fontsize=8.5, color=TEXT2)
    fig.tight_layout(rect=(0, 0.03, 1, 0.95))
    fig.savefig(path, facecolor='white')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--csv', default=os.path.join(ROOT, 'experiments', 'results.csv'))
    parser.add_argument('--docs', default=os.path.join(ROOT, 'docs'))
    args = parser.parse_args()
    rows = load_rows(args.csv)
    ref = reference()
    write_table(rows, ref, os.path.join(args.docs, 't5_table.md'))
    plot(rows, ref, os.path.join(args.docs, 't5_smoothing.png'))
    plot_reference(ref, os.path.join(args.docs, 't5_reference.png'))
    print(f'{len(rows)} успішних польотів -> docs/t5_table.md, docs/t5_smoothing.png, '
          'docs/t5_reference.png')


if __name__ == '__main__':
    main()
