"""
Скорочення і згладжування шляху (розділ 8.3 методичних вказівок).

Скорочення: з шляху клітинок лишаються лише вершини (точки зміни напрямку).
Геометрія шляху не змінюється, тому режим 'none' - це шлях планувальника.

Згладжування (досліджуваний параметр варіанта 31) - ітеративне видалення
вершин, які можна обійти прямим відрізком без перешкод:
    'none'          - лише скорочення;
    'one_pass'      - одна ітерація;
    'until_stable'  - ітерації до припинення змін (базовий режим).

Одна ітерація: кожна внутрішня вершина p[i] перевіряється відносно сусідів
p[i-1], p[i+1] зі списку на початку ітерації і видаляється, якщо відрізок
p[i-1]-p[i+1] вільний. Дві сусідні вершини за одну ітерацію не видаляються,
тому відрізок, що з'явився, завжди перевірений.

Відрізок вільний, якщо всі клітинки, яких він торкається (суперпокриття,
з обома клітинками при проході через кут), прохідні.

Невідомі клітинки: скорочення p[i-1]-p[i+1] дозволене, якщо довжина його
частини в невідомих клітинках не більша, ніж у ділянки p[i-1]-p[i]-p[i+1],
яку воно замінює (довжина відрізка x частка невідомих клітинок у його
суперпокритті).
Так шлях випрямляється всередині невідомої зони, але не «зрізає» в неї з
відомого вільного простору, якого планувальник уникав через вищу вартість.
"""
import math
from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np

Cell = Tuple[int, int]  # (col, row)

SMOOTHING_MODES = ('none', 'one_pass', 'until_stable')


def supercover_line(start: Cell, end: Cell) -> List[Cell]:
    """
    Усі клітинки, яких торкається відрізок між центрами клітинок start і end.

    Алгоритм Е. Деду (supercover Брезенхема): при проході рівно через кут
    сітки додаються обидві суміжні клітинки.
    """
    x, y = start
    x1, y1 = end
    dx, dy = x1 - x, y1 - y
    xstep = 1 if dx >= 0 else -1
    ystep = 1 if dy >= 0 else -1
    dx, dy = abs(dx), abs(dy)
    ddx, ddy = 2 * dx, 2 * dy
    cells = [(x, y)]
    if ddx >= ddy:
        error_prev = error = dx
        for _ in range(dx):
            x += xstep
            error += ddy
            if error > ddx:
                y += ystep
                error -= ddx
                if error + error_prev < ddx:
                    cells.append((x, y - ystep))
                elif error + error_prev > ddx:
                    cells.append((x - xstep, y))
                else:
                    cells.append((x, y - ystep))
                    cells.append((x - xstep, y))
            cells.append((x, y))
            error_prev = error
    else:
        error_prev = error = dy
        for _ in range(dy):
            y += ystep
            error += ddx
            if error > ddy:
                x += xstep
                error -= ddy
                if error + error_prev < ddy:
                    cells.append((x - xstep, y))
                elif error + error_prev > ddy:
                    cells.append((x, y - ystep))
                else:
                    cells.append((x - xstep, y))
                    cells.append((x, y - ystep))
            cells.append((x, y))
            error_prev = error
    return cells


def line_of_sight(traversable: np.ndarray) -> Callable[[Cell, Cell], bool]:
    """Функція перевірки відрізка на масиві traversable[row, col]."""
    height, width = traversable.shape

    def check(a: Cell, b: Cell) -> bool:
        for col, row in supercover_line(a, b):
            if not (0 <= col < width and 0 <= row < height) or not traversable[row, col]:
                return False
        return True

    return check


def shortcut_check(traversable: np.ndarray,
                   unknown: Optional[np.ndarray] = None) -> Callable[[Cell, Cell, Cell], bool]:
    """
    Функція: чи можна замінити ламану a-b-c відрізком a-c.

    traversable - клітинки без перешкод (невідомі включно);
    unknown - невідомі клітинки (None: невідомих немає).
    """
    visible = line_of_sight(traversable)
    if unknown is None:
        return lambda a, b, c: visible(a, c)

    def unknown_length(p: Cell, q: Cell) -> float:
        cells = supercover_line(p, q)
        fraction = sum(1 for col, row in cells if unknown[row, col]) / len(cells)
        return math.dist(p, q) * fraction

    def check(a: Cell, b: Cell, c: Cell) -> bool:
        if not visible(a, c):
            return False
        replaced = unknown_length(a, b) + unknown_length(b, c)
        return unknown_length(a, c) <= replaced + 1e-9

    return check


def _cross(o: Cell, a: Cell, b: Cell) -> int:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _dot(o: Cell, a: Cell, b: Cell) -> int:
    return (a[0] - o[0]) * (b[0] - a[0]) + (a[1] - o[1]) * (b[1] - a[1])


def is_turn(prev: Cell, point: Cell, nxt: Cell) -> bool:
    """Чи змінюється напрямок руху в точці point (поворот або розворот)."""
    return _cross(prev, point, nxt) != 0 or _dot(prev, point, nxt) < 0


def remove_collinear(points: Sequence[Cell]) -> List[Cell]:
    """Лишає кінці шляху і вершини; прибирає повтори і точки на прямій."""
    deduplicated: List[Cell] = []
    for point in points:
        if not deduplicated or deduplicated[-1] != point:
            deduplicated.append(point)
    if len(deduplicated) <= 2:
        return deduplicated
    result = [deduplicated[0]]
    for i in range(1, len(deduplicated) - 1):
        if is_turn(result[-1], deduplicated[i], deduplicated[i + 1]):
            result.append(deduplicated[i])
    result.append(deduplicated[-1])
    return result


def count_turns(points: Sequence[Cell]) -> int:
    """Кількість змін напрямку між послідовними відрізками."""
    points = remove_collinear(points)
    return sum(
        1 for i in range(1, len(points) - 1)
        if is_turn(points[i - 1], points[i], points[i + 1])
    )


def smoothing_pass(points: Sequence[Cell],
                   can_shortcut: Callable[[Cell, Cell, Cell], bool]) -> List[Cell]:
    """Одна ітерація згладжування (див. опис модуля)."""
    if len(points) <= 2:
        return list(points)
    result = [points[0]]
    previous_removed = False
    for i in range(1, len(points) - 1):
        if not previous_removed and can_shortcut(points[i - 1], points[i], points[i + 1]):
            previous_removed = True
            continue
        result.append(points[i])
        previous_removed = False
    result.append(points[-1])
    return remove_collinear(result)


def smooth_path(cells: Sequence[Cell], traversable: np.ndarray, mode: str,
                unknown: Optional[np.ndarray] = None) -> List[Cell]:
    """
    Скорочення + згладжування шляху клітинок у заданому режимі.

    traversable[row, col] - клітинки без перешкод з урахуванням відступу,
    unknown[row, col] - невідомі клітинки (див. правило в описі модуля).
    """
    if mode not in SMOOTHING_MODES:
        raise ValueError(f'unknown smoothing mode {mode!r}, expected one of {SMOOTHING_MODES}')
    points = remove_collinear(cells)
    if mode == 'none':
        return points
    can_shortcut = shortcut_check(traversable, unknown)
    if mode == 'one_pass':
        return smoothing_pass(points, can_shortcut)
    while True:
        smoothed = smoothing_pass(points, can_shortcut)
        if smoothed == points:
            return points
        points = smoothed
