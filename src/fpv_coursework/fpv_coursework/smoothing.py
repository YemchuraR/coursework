"""Шлях: лише вершини, згладжування none | one_pass | until_stable (8.3)."""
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


def line(a, b, free, unknown):
    """(відрізок вільний?, довжина його частини в невідомих клітинках)."""
    cells = supercover_line(a, b)
    ok = all(0 <= c < free.shape[1] and 0 <= r < free.shape[0] and free[r, c] for c, r in cells)
    return ok, math.dist(a, b) * sum(1 for c, r in cells if ok and unknown[r, c]) / len(cells)


def can_shortcut(a, b, c, free, unknown):
    """Вершину b видаляємо, якщо a-c вільний і не довший у невідомих клітинках, ніж a-b-c."""
    ok, unknown_ac = line(a, c, free, unknown)
    return ok and unknown_ac <= line(a, b, free, unknown)[1] + line(b, c, free, unknown)[1] + 1e-9


def smoothing_pass(points, free, unknown):
    result = [points[0]]
    removed = False
    for prev, point, nxt in zip(points, points[1:], points[2:]):
        if not removed and can_shortcut(prev, point, nxt, free, unknown):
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
    while True:
        smoothed = smoothing_pass(points, free, unknown)
        if mode == 'one_pass' or smoothed == points:
            return smoothed
        points = smoothed
