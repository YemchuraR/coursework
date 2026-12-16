"""
Маршрут з YAML (config/route_r03.yaml): зміщення (dx; dy) від фактичного старту.

Абсолютна точка за формулами (3)-(4) методички: x = x0 - dx, y = y0 - dy.
"""
from dataclasses import dataclass
import math

import yaml

MIN_WAYPOINTS = 4  # FR-4


@dataclass(frozen=True)
class Route:
    name: str
    offsets: tuple

    def absolute(self, start):
        x0, y0 = start
        return [(x0 - dx, y0 - dy) for dx, dy in self.offsets]

    def __len__(self):
        return len(self.offsets)


def route_from_dict(data):
    """Route зі словника формату файлу; помилки формату -> ValueError (п. 8.5)."""
    try:
        section = data['route']
        offsets = tuple((float(dx), float(dy)) for dx, dy in section['waypoints'])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f'invalid route file: {error!r}') from None
    if not all(math.isfinite(v) for point in offsets for v in point):
        raise ValueError('route waypoints must be finite numbers')
    if len(offsets) < MIN_WAYPOINTS:
        raise ValueError(f'route needs at least {MIN_WAYPOINTS} waypoints, got {len(offsets)}')
    return Route(str(section.get('name', 'unnamed')), offsets)


def load_route(path):
    with open(path, encoding='utf-8') as stream:
        return route_from_dict(yaml.safe_load(stream))
