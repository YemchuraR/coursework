"""
Маршрут місії: завантаження з YAML і перехід до абсолютних координат.

Формат файлу (config/route_r03.yaml):
    route:
      name: R03
      waypoints:            # (dx; dy), м, від фактичного старту
        - [4.6, 1.4]
        ...

Абсолютна точка за формулами (3)-(4) методичних вказівок:
    x_target = x0 - dx,   y_target = y0 - dy
"""
from dataclasses import dataclass
import math
from typing import List, Tuple

import yaml

Point = Tuple[float, float]

MIN_WAYPOINTS = 4  # FR-4


@dataclass(frozen=True)
class Route:
    """Іменована послідовність зміщень контрольних точок."""

    name: str
    offsets: Tuple[Point, ...]

    def absolute(self, start: Point) -> List[Point]:
        """Абсолютні координати точок відносно фактичного старту start."""
        x0, y0 = start
        return [(x0 - dx, y0 - dy) for dx, dy in self.offsets]

    def __len__(self) -> int:
        return len(self.offsets)


def route_from_dict(data: dict, min_waypoints: int = MIN_WAYPOINTS) -> Route:
    """Route зі словника формату файлу маршруту (з перевірками)."""
    if not isinstance(data, dict) or 'route' not in data:
        raise ValueError("route file must contain a 'route' section")
    section = data['route']
    name = str(section.get('name', 'unnamed'))
    raw = section.get('waypoints')
    if not isinstance(raw, list):
        raise ValueError(f"route {name}: 'waypoints' must be a list of [dx, dy]")
    offsets = []
    for i, item in enumerate(raw, 1):
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            raise ValueError(f'route {name}: waypoint {i} must be [dx, dy], got {item!r}')
        try:
            dx, dy = float(item[0]), float(item[1])
        except (TypeError, ValueError):
            raise ValueError(f'route {name}: waypoint {i} is not numeric: {item!r}') from None
        if not (math.isfinite(dx) and math.isfinite(dy)):
            raise ValueError(f'route {name}: waypoint {i} is not finite: {item!r}')
        offsets.append((dx, dy))
    if len(offsets) < min_waypoints:
        raise ValueError(
            f'route {name}: at least {min_waypoints} waypoints required, got {len(offsets)}')
    return Route(name, tuple(offsets))


def load_route(path: str, min_waypoints: int = MIN_WAYPOINTS) -> Route:
    """Завантажує маршрут з YAML-файлу."""
    with open(path, encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    return route_from_dict(data, min_waypoints)
