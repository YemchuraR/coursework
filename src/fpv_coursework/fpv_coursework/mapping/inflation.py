"""
Роздування перешкод на безпечний відступ (розділ 8.2 методичних вказівок).

Значення клітинок OccupancyGrid: 0..100 - імовірність зайнятості, -1 - невідома.
Клітинка вважається зайнятою, якщо її значення >= occupied_threshold.
Заблокованими стають усі клітинки, центр яких лежить не далі за safety_margin
від центру будь-якої зайнятої клітинки.

Невідомі клітинки не роздуваються: за методичкою через них дозволено
планувати з підвищеною вартістю, а безпосередній рух контролює LiDAR.
"""
import math
from typing import Sequence

import numpy as np

FREE = 0
OCCUPIED = 100
UNKNOWN = -1
DEFAULT_OCCUPIED_THRESHOLD = 65


def grid_from_data(data: Sequence[int], width: int, height: int) -> np.ndarray:
    """Масив OccupancyGrid.data -> 2D масив [row, col] (рядок = y)."""
    if len(data) != width * height:
        raise ValueError(
            f'data has {len(data)} cells, expected {width}x{height}={width * height}'
        )
    return np.asarray(data, dtype=np.int16).reshape(height, width)


def occupied_mask(grid: np.ndarray,
                  occupied_threshold: int = DEFAULT_OCCUPIED_THRESHOLD) -> np.ndarray:
    """Булева маска зайнятих клітинок."""
    if not 0 < occupied_threshold <= OCCUPIED:
        raise ValueError(
            f'occupied_threshold must be in 1..{OCCUPIED}, got {occupied_threshold}'
        )
    return np.asarray(grid) >= occupied_threshold


def disk_offsets(radius_m: float, resolution: float) -> np.ndarray:
    """Зсуви (drow, dcol) клітинок у колі радіуса radius_m, масив N x 2."""
    if radius_m < 0.0:
        raise ValueError(f'radius must be >= 0, got {radius_m}')
    if not resolution > 0.0:
        raise ValueError(f'resolution must be > 0, got {resolution}')
    reach = math.floor(radius_m / resolution + 1e-9)
    steps = np.arange(-reach, reach + 1)
    drow, dcol = np.meshgrid(steps, steps, indexing='ij')
    # Допуск, щоб клітинка рівно на відстані radius не випадала через округлення
    inside = (drow ** 2 + dcol ** 2) * resolution ** 2 <= radius_m ** 2 + 1e-9
    return np.stack([drow[inside], dcol[inside]], axis=1)


def inflate_obstacles(grid: np.ndarray,
                      resolution: float,
                      safety_margin: float,
                      occupied_threshold: int = DEFAULT_OCCUPIED_THRESHOLD) -> np.ndarray:
    """
    Булева маска клітинок, заблокованих перешкодами з урахуванням відступу.

    grid - 2D масив значень OccupancyGrid [row, col]. Межі карти не
    «загортаються»: перешкода біля краю не блокує протилежний край.
    """
    grid = np.asarray(grid)
    if grid.ndim != 2:
        raise ValueError(f'grid must be 2D, got shape {grid.shape}')
    # Перевіряємо параметри одразу, а не лише коли на карті є перешкоди
    offsets = disk_offsets(safety_margin, resolution)
    occupied = occupied_mask(grid, occupied_threshold)
    blocked = occupied.copy()
    height, width = occupied.shape
    if not occupied.any():
        return blocked

    for drow, dcol in offsets:
        if drow == 0 and dcol == 0:
            continue
        if abs(drow) >= height or abs(dcol) >= width:
            continue
        # blocked[r + drow, c + dcol] |= occupied[r, c] у межах карти
        src_rows, dst_rows = _shifted_slices(drow, height)
        src_cols, dst_cols = _shifted_slices(dcol, width)
        blocked[dst_rows, dst_cols] |= occupied[src_rows, src_cols]
    return blocked


def _shifted_slices(shift: int, size: int):
    """Зрізи джерела і призначення для зсуву на shift (|shift| < size)."""
    if shift >= 0:
        return slice(0, size - shift), slice(shift, size)
    return slice(-shift, size), slice(0, size + shift)
