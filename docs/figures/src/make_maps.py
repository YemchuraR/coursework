#!/usr/bin/env python3
"""
Карти для записки: світ, маршрут R03, перешкоди Т3/Т4, траєкторії Т5.

Стіни - з maze.sdf, шляхи - планувальник вузла на еталонній карті (як scripts/check_route.py),
траєкторії - записи польотів experiments/runs/*.json.
    python3 docs/figures/src/make_maps.py
"""
import importlib.util
import json
import os
from types import SimpleNamespace as NS

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
OUT = os.path.dirname(HERE)
spec = importlib.util.spec_from_file_location('check_route', os.path.join(ROOT, 'scripts', 'check_route.py'))
cr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cr)
plan, Mission, load_route = cr.plan, cr.Mission, cr.load_route

BLUE, ORANGE, AQUA, TEXT, MUTED = '#257de0', '#f47230', '#00b894', '#191919', '#666666'
OBST = '#c62828'
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.edgecolor': '#bbbbbb',
                     'axes.labelcolor': MUTED, 'xtick.color': MUTED, 'ytick.color': MUTED})
START = (2.0, 4.5)
XLIM, YLIM = (-8.0, 4.0), (1.0, 10.0)

with open(os.path.join(cr.CONFIG, 'mission_params.yaml')) as f:
    P = yaml.safe_load(f)['/**']['ros__parameters']
WALLS = cr.walls(cr.WORLD)
mission = Mission(load_route(os.path.join(cr.CONFIG, 'route_r03.yaml'))[1], {})
mission.set_start(START)
POINTS = [START] + list(mission.waypoints)
LABELS = ['S'] + [f'P{i}' for i in range(1, len(POINTS))]


def cfg(smoothing):
    return NS(**dict(P, smoothing=smoothing), **P['planner'])


def route(shapes, smoothing, points=POINTS):
    wmap = cr.world_map(shapes)
    out = []
    for a, b in zip(points, points[1:]):
        path, _, error = plan(wmap, a, b, cfg(smoothing))
        assert path, error
        out += list(path) if not out else list(path)[1:]
    return np.array(out)


def corners(w):
    x, y, yaw, sx, sy = w
    c, s = np.cos(yaw), np.sin(yaw)
    loc = np.array([[-sx, -sy], [sx, -sy], [sx, sy], [-sx, sy]]) / 2
    return np.column_stack((x + c * loc[:, 0] - s * loc[:, 1], y + s * loc[:, 0] + c * loc[:, 1]))


def base(ax, shapes=WALLS, labels=True, margin=True):
    """Стіни, зона відступу 0,5 м (контур), точки маршруту."""
    if margin:
        xs, ys = np.meshgrid(np.linspace(*XLIM, 481), np.linspace(*YLIM, 361))
        d = np.min([cr.distance(w, xs, ys) for w in shapes], axis=0)
        ax.contourf(xs, ys, d, levels=[-1, P['safety_margin']], colors=['#ececec'])
    for w in WALLS:
        ax.add_patch(Polygon(corners(w), closed=True, color='#555555', lw=0))
    for (x, y), name in zip(POINTS, LABELS):
        ax.plot(x, y, 'o', ms=7, color='white', mec=TEXT, mew=1.5, zorder=5)
        if labels:
            ax.annotate(name, (x, y), xytext=(6, 6), textcoords='offset points', fontsize=10,
                        fontweight='bold', color=TEXT, zorder=6)
    ax.set_xlim(*XLIM)
    ax.set_ylim(*YLIM)
    ax.set_aspect('equal')
    ax.grid(color='#eeeeee', lw=0.6)
    ax.set_axisbelow(True)
    ax.set_xlabel('x, м')
    ax.set_ylabel('y, м')


def obstacle(ax, x, y, r=0.3):
    ax.add_patch(Circle((x, y), r, color=OBST, zorder=4))
    ax.add_patch(Circle((x, y), r + P['safety_margin'], fill=False, ec=OBST, ls=':', lw=1, zorder=4))


def run(name):
    with open(os.path.join(ROOT, 'experiments', 'runs', f'{name}.json')) as f:
        return np.array(json.load(f)['trajectory'])[:, 1:]


def map_route():
    fig, ax = plt.subplots(figsize=(10, 7.6))
    base(ax)
    ref = route(WALLS, 'until_stable')
    ax.plot(ref[:, 0], ref[:, 1], color=BLUE, lw=2, label='План A* + згладжування until_stable (еталонна карта), 19,58 м')
    tr = run('T2_until_stable_1')
    ax.plot(tr[:, 0], tr[:, 1], color=ORANGE, lw=1.5, ls='--', label='Фактична траєкторія польоту Т2, 19,82 м')
    ax.fill([], [], color='#ececec', label='Зона безпечного відступу 0,5 м')
    ax.legend(loc='upper right', frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, '06_map_route.png'), dpi=200)
    plt.close(fig)


def obstacles():
    """Шлях до P1 без перешкоди і з нею (той самий планувальник, еталонна карта)."""
    cases = [('Т3: статична перешкода (0,8; 5,9) до зльоту', (0.8, 5.9), START),
             ('Т4: динамічна перешкода (−1,8; 7,5), дрон у (0,33; 6,14)', (-1.8, 7.5), (0.33, 6.14))]
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.6))
    for ax, (title, ob, frm) in zip(axes, cases):
        base(ax, WALLS + [ob + (0.3,)])
        p1 = POINTS[1]
        before = route(WALLS, 'until_stable', [frm, p1])
        after = route(WALLS + [ob + (0.3,)], 'until_stable', [frm, p1])
        ax.plot(before[:, 0], before[:, 1], color=MUTED, lw=2, ls='--', label='Шлях до появи перешкоди')
        ax.plot(after[:, 0], after[:, 1], color=BLUE, lw=2, label='Перебудований шлях')
        obstacle(ax, *ob)
        ax.plot(*frm, 's', color=ORANGE, ms=8, zorder=6, label='Позиція дрона при плануванні')
        ax.plot([], [], 'o', color=OBST, label='Перешкода R = 0,3 м (пунктир - відступ)')
        ax.set_title(title, fontsize=11, color=TEXT, loc='left')
        ax.legend(loc='upper right', frameon=False, fontsize=8)
    fig.text(0.01, 0.01, 'Розрахунок планувальником вузла на еталонній карті стін (check_route.py); '
             'у польоті шлях будується за картою SLAM і сканом LiDAR.', fontsize=8, color=MUTED)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(os.path.join(OUT, '07_obstacle_replan.png'), dpi=200)
    plt.close(fig)


def t5_trajectories():
    modes = [('none', 'T5_none_1', ORANGE), ('one_pass', 'T5_one_pass_1', AQUA),
             ('until_stable', 'T5_until_stable_2', BLUE)]
    fig, axes = plt.subplots(1, 3, figsize=(16, 5.2), sharey=True)
    for ax, (mode, name, color) in zip(axes, modes):
        base(ax, labels=True)
        ref = route(WALLS, mode)
        tr = run(name)
        flown = float(np.sum(np.hypot(*np.diff(tr, axis=0).T)))
        ax.plot(ref[:, 0], ref[:, 1], color=MUTED, lw=1, ls='--', label='План на еталонній карті')
        ax.plot(tr[:, 0], tr[:, 1], color=color, lw=2, label=f'Траєкторія {name} ({flown:.1f} м)'.replace('.', ','))
        ax.set_title(f'smoothing: {mode}', fontsize=11, color=TEXT, loc='left')
        ax.legend(loc='upper right', frameon=False, fontsize=8)
        ax.set_xlim(-7, 3)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, '08_t5_trajectories.png'), dpi=200)
    plt.close(fig)


if __name__ == '__main__':
    map_route()
    obstacles()
    t5_trajectories()
