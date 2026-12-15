"""
Планування шляху між двома точками світу: перевірки, пошук, згладжування, метрики.

Не залежить від конкретного алгоритму (отримує GridPlanner) і від ROS.
"""
import math
import time
from typing import List, Sequence, Tuple

from ..mapping.planning_grid import PlanningGrid
from .base import Cell, GridPlanner, PlanMetrics, PlanResult, PlanStatus
from .smoothing import count_turns, smooth_path

Point = Tuple[float, float]


def plan_path(planner: GridPlanner,
              grid: PlanningGrid,
              start: Point,
              goal: Point,
              smoothing_mode: str = 'until_stable') -> PlanResult:
    """
    Шлях від start до goal (координати світу, м).

    Якщо старт у зоні безпечного відступу (але не в перешкоді), шлях
    починається відрізком до найближчої вільної клітинки. Перша і остання
    точки результату - точні start і goal, проміжні - центри клітинок.
    """
    t0 = time.perf_counter()
    geometry = grid.geometry
    start_cell = geometry.world_to_cell(*start)
    goal_cell = geometry.world_to_cell(*goal)

    def fail(status: PlanStatus, message: str, expanded: int = 0) -> PlanResult:
        metrics = PlanMetrics(planning_time_ms=_elapsed_ms(t0), expanded_cells=expanded)
        return PlanResult(status, message, metrics=metrics)

    for name, point, cell in (('start', start, start_cell), ('goal', goal, goal_cell)):
        if not geometry.contains(cell):
            return fail(PlanStatus.NO_PATH,
                        f'{name} ({point[0]:.2f}; {point[1]:.2f}) is outside the map')

    if grid.is_occupied(start_cell):
        return fail(PlanStatus.START_IN_OBSTACLE,
                    f'start ({start[0]:.2f}; {start[1]:.2f}) is inside an obstacle')
    if grid.is_occupied(goal_cell):
        return fail(PlanStatus.GOAL_IN_OBSTACLE,
                    f'goal ({goal[0]:.2f}; {goal[1]:.2f}) is inside an obstacle')
    if grid.is_blocked(goal_cell):
        return fail(PlanStatus.GOAL_IN_SAFETY_MARGIN,
                    f'goal ({goal[0]:.2f}; {goal[1]:.2f}) is closer to an obstacle '
                    f'than the safety margin')

    prefix: List[Cell] = []
    search_start = start_cell
    if grid.is_blocked(start_cell):
        escape = grid.escape_path(start_cell, _blocked_reach_cells(grid))
        if escape is None:
            return fail(PlanStatus.START_TRAPPED,
                        f'start ({start[0]:.2f}; {start[1]:.2f}) is within the safety '
                        f'margin and no free cell is reachable')
        prefix, search_start = escape[:-1], escape[-1]

    search = planner.search(grid.cost, search_start, goal_cell)
    if not search.found:
        return fail(PlanStatus.NO_PATH,
                    f'no path from ({start[0]:.2f}; {start[1]:.2f}) to '
                    f'({goal[0]:.2f}; {goal[1]:.2f}) with {planner.name}',
                    search.expanded_cells)

    raw_cells = prefix + search.cells
    # Клітинки виходу із зони відступу заблоковані, але шлях уже через них
    # проходить; решта перевіряється як звичайно
    traversable = ~grid.blocked
    for col, row in prefix:
        traversable[row, col] = True
    cells = smooth_path(raw_cells, traversable, smoothing_mode, grid.unknown)

    centers = [geometry.cell_to_world(*cell) for cell in cells]
    points = [start] + centers[1:-1] + [goal]
    raw_points = [start] + [geometry.cell_to_world(*c) for c in raw_cells[1:-1]] + [goal]
    straight, diagonal = _count_moves(raw_cells)

    metrics = PlanMetrics(
        planning_time_ms=_elapsed_ms(t0),
        expanded_cells=search.expanded_cells,
        raw_path_length_m=path_length(raw_points),
        path_length_m=path_length(points),
        straight_moves=straight,
        diagonal_moves=diagonal,
        turns=count_turns(cells),
        unknown_cells_on_path=sum(1 for c in raw_cells if grid.is_unknown(c)),
        raw_waypoints=len(raw_cells),
        waypoints=len(points),
    )
    return PlanResult(PlanStatus.OK, f'path found with {planner.name}',
                      points=points, raw_cells=raw_cells, cells=cells, metrics=metrics)


def path_length(points: Sequence[Point]) -> float:
    """Сума довжин відрізків ламаної, м."""
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def _count_moves(cells: Sequence[Cell]) -> Tuple[int, int]:
    straight = diagonal = 0
    for (c0, r0), (c1, r1) in zip(cells, cells[1:]):
        if c0 != c1 and r0 != r1:
            diagonal += 1
        else:
            straight += 1
    return straight, diagonal


def _blocked_reach_cells(grid: PlanningGrid) -> int:
    """
    Максимум кроків (4-сусідство), щоб вийти з зони безпечного відступу.

    Найдальша точка зони - на відстані відступу r від перешкоди; кроками по
    осях до її межі щонайбільше r * sqrt(2), +2 клітинки на дискретизацію.
    """
    reach_m = grid.safety_margin * math.sqrt(2.0)
    return grid.geometry.meters_to_cells(reach_m) + 2


def _elapsed_ms(t0: float) -> float:
    return (time.perf_counter() - t0) * 1000.0
