"""
Скорочення і згладжування шляху (розділ 8.3 методички; досліджуваний параметр).

Скорочення: з шляху клітинок лишаються лише вершини (зміни напрямку).
Згладжування - видалення вершини p[i], якщо відрізок p[i-1]-p[i+1] вільний:
    none          - лише скорочення;
    one_pass      - одна ітерація;
    until_stable  - ітерації, доки шлях змінюється (базовий режим).
За одну ітерацію дві сусідні вершини не видаляються.

Невідомі клітинки: скорочення дозволене, якщо його частина в невідомих
клітинках не довша, ніж у ділянки, яку воно замінює. Так шлях не «зрізає»
з відомого простору в невідомий, якого планувальник уникав через вищу вартість.
"""
import math

import numpy as np

MODES = ('none', 'one_pass', 'until_stable')


def supercover_line(a, b):
    """Усі клітинки, яких торкається відрізок між центрами a і b (через кут - обидві)."""
    (x, y), (x1, y1) = a, b
    nx, ny = abs(x1 - x), abs(y1 - y)
    sx, sy = (1 if x1 > x else -1), (1 if y1 > y else -1)
    cells = [(x, y)]
    ix = iy = 0
    while ix < nx or iy < ny:
        # Яку межу клітинки (вертикальну чи горизонтальну) відрізок перетне першою
        d = (1 + 2 * ix) * ny - (1 + 2 * iy) * nx
        if d == 0:  # рівно через кут
            cells += [(x + sx, y), (x, y + sy)]
            x, y, ix, iy = x + sx, y + sy, ix + 1, iy + 1
        elif d < 0:
            x, ix = x + sx, ix + 1
        else:
            y, iy = y + sy, iy + 1
        cells.append((x, y))
    return cells


def is_turn(prev, point, nxt):
    """Чи змінюється напрямок у point (поворот або розворот)."""
    ax, ay = point[0] - prev[0], point[1] - prev[1]
    bx, by = nxt[0] - point[0], nxt[1] - point[1]
    return ax * by - ay * bx != 0 or ax * bx + ay * by < 0


def remove_collinear(points):
    """Лишає кінці і вершини; прибирає повтори і точки на прямій."""
    points = [p for i, p in enumerate(points) if i == 0 or p != points[i - 1]]
    if len(points) <= 2:
        return points
    result = [points[0]]
    for i in range(1, len(points) - 1):
        if is_turn(result[-1], points[i], points[i + 1]):
            result.append(points[i])
    return result + [points[-1]]


def count_turns(points):
    return max(len(remove_collinear(points)) - 2, 0)


def make_shortcut_check(traversable, unknown):
    """Функція: чи можна замінити ламану a-b-c відрізком a-c."""
    height, width = traversable.shape

    def line(a, b):
        cells = supercover_line(a, b)
        free = all(0 <= c < width and 0 <= r < height and traversable[r, c] for c, r in cells)
        unknown_part = sum(1 for c, r in cells if free and unknown[r, c]) / len(cells)
        return free, math.dist(a, b) * unknown_part

    def check(a, b, c):
        free, unknown_ac = line(a, c)
        return free and unknown_ac <= line(a, b)[1] + line(b, c)[1] + 1e-9

    return check


def smoothing_pass(points, can_shortcut):
    result = [points[0]]
    removed = False
    for i in range(1, len(points) - 1):
        if not removed and can_shortcut(points[i - 1], points[i], points[i + 1]):
            removed = True
            continue
        result.append(points[i])
        removed = False
    return remove_collinear(result + [points[-1]])


def smooth_path(cells, traversable, mode, unknown=None):
    """Режим mode; traversable - без перешкод і відступу, unknown - невідомі (None - немає)."""
    if mode not in MODES:
        raise ValueError(f'unknown smoothing mode {mode!r}, expected one of {MODES}')
    points = remove_collinear(cells)
    if mode == 'none' or len(points) <= 2:
        return points
    if unknown is None:
        unknown = np.zeros(traversable.shape, dtype=bool)
    check = make_shortcut_check(traversable, unknown)
    while True:
        smoothed = smoothing_pass(points, check)
        if mode == 'one_pass' or smoothed == points:
            return smoothed
        points = smoothed
