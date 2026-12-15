#!/usr/bin/env python3
"""Перевірка, що LiDAR бачить реальні перешкоди, а не лише range_min.

Код виходу 0 - скан коректний, 1 - помилка або немає даних.
"""
import math
import sys

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

TIMEOUT_SEC = 10.0


def main():
    rclpy.init()
    node = rclpy.create_node('check_scan')
    scans = []
    node.create_subscription(
        LaserScan, '/scan', scans.append, qos_profile_sensor_data)

    deadline = node.get_clock().now().nanoseconds + TIMEOUT_SEC * 1e9
    while not scans and node.get_clock().now().nanoseconds < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()

    if not scans:
        print('немає повідомлень /scan')
        return 1

    scan = scans[0]
    ranges = list(scan.ranges)
    finite = [r for r in ranges if math.isfinite(r)]
    at_min = sum(1 for r in finite if r <= scan.range_min + 1e-3)
    valid = [r for r in finite if scan.range_min + 1e-3 < r < scan.range_max]
    print(f'променів {len(ranges)}, валідних {len(valid)}, '
          f'= range_min {at_min}, frame {scan.header.frame_id}')
    if valid:
        print(f'найближча перешкода {min(valid):.2f} м')
    if len(ranges) and at_min > 0.9 * len(ranges):
        print('майже всі промені = range_min: збій рендерингу gpu_lidar '
              '(див. SIM_SOFTWARE_GL у start_sim.sh)')
        return 1
    if not valid:
        print('немає жодного валідного відбиття')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
