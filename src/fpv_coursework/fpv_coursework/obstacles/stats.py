"""Метрики реакції на перешкоди (таблиця 7 методички, етап 9)."""
from dataclasses import dataclass, field
import math
from typing import List


@dataclass
class ObstacleStats:
    plans: int = 0                   # усі побудови шляху
    blockages: int = 0               # виявлено перешкоду на шляху (п. 8.4)
    critical_stops: int = 0          # з них - ближче критичної відстані (FR-10)
    blockage_replans: int = 0        # успішні перебудови після блокування
    stop_durations: List[float] = field(default_factory=list)  # с, зупинка -> рух
    min_lidar_distance: float = math.inf  # м, за весь політ FLYING

    def observe_lidar(self, distance: float) -> None:
        self.min_lidar_distance = min(self.min_lidar_distance, distance)

    def summary(self) -> str:
        stops = self.stop_durations
        stop_text = (f'{len(stops)} stops, total {sum(stops):.1f} s, max {max(stops):.1f} s'
                     if stops else 'no stops')
        return (f'{self.plans} plans, {self.blockages} blockages '
                f'({self.critical_stops} by critical distance), '
                f'{self.blockage_replans} replans after blockage, {stop_text}, '
                f'min LiDAR distance {self.min_lidar_distance:.2f} m')
