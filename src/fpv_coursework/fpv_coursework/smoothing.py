"""
Скорочення (лише вершини) і згладжування шляху: none | one_pass | until_stable (8.3).

Вершина p[i] видаляється, якщо відрізок p[i-1]-p[i+1] вільний і не довший у невідомих клітинках.
"""
import math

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


def remove_collinear(points):
    """Лишає кінці і точки, де змінюється напрямок (поворот або розворот)."""
    if len(points) <= 2:
        return list(points)
    result = [points[0]]
    for point, nxt in zip(points[1:-1], points[2:]):
        ax, ay = point[0] - result[-1][0], point[1] - result[-1][1]
        bx, by = nxt[0] - point[0], nxt[1] - point[1]
        if ax * by - ay * bx != 0 or ax * bx + ay * by < 0:
            result.append(point)
    return result + [points[-1]]


def count_turns(points):
    return max(len(remove_collinear(points)) - 2, 0)


def shortcut_check(free, unknown):
    """Функція: чи можна замінити ламану a-b-c відрізком a-c."""
    height, width = free.shape

    def line(a, b):
        """(відрізок вільний?, довжина його частини в невідомих клітинках)."""
        cells = supercover_line(a, b)
        ok = all(0 <= c < width and 0 <= r < height and free[r, c] for c, r in cells)
        unknown_part = sum(1 for c, r in cells if ok and unknown[r, c]) / len(cells)
        return ok, math.dist(a, b) * unknown_part

    def check(a, b, c):
        ok, unknown_ac = line(a, c)
        return ok and unknown_ac <= line(a, b)[1] + line(b, c)[1] + 1e-9

    return check


def smoothing_pass(points, can_shortcut):
    result = [points[0]]
    removed = False
    for prev, point, nxt in zip(points, points[1:], points[2:]):
        if not removed and can_shortcut(prev, point, nxt):
            removed = True
            continue
        result.append(point)
        removed = False
    return remove_collinear(result + [points[-1]])


def smooth_path(cells, free, unknown, mode):
    """Вершини шляху; free - без перешкод і зони відступу, unknown - невідомі клітинки."""
    points = remove_collinear(cells)
    if mode == 'none' or len(points) <= 2:
        return points
    check = shortcut_check(free, unknown)
    while True:
        smoothed = smoothing_pass(points, check)
        if mode == 'one_pass' or smoothed == points:
            return smoothed
        points = smoothed
