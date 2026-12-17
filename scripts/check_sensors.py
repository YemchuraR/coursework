#!/usr/bin/env python3
"""
Т1: LiDAR бачить перешкоди (не лише range_min) і є TF map -> odom -> base_link -> base_scan.

Рядки 'OK ...' / 'MISSING ...' для check_system.sh; код виходу 1 - є проблеми.
SIM_SLAM=0 - TF map -> odom не перевіряється.
"""
import os
import sys
import time
from types import SimpleNamespace as NS

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

PAIRS = [('map', 'odom')] * (os.environ.get('SIM_SLAM', '1') == '1') + [
    ('odom', 'base_link'), ('base_link', 'base_scan')]


def main():
    rclpy.init()
    # Час симуляції: штампи TF у ньому, інакше буфер вважатиме їх застарілими
    node = rclpy.create_node('check_sensors',
                             parameter_overrides=[Parameter('use_sim_time', value=True)])
    scans, found, tf = [], {}, Buffer()
    node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
    listener = TransformListener(tf, node)  # noqa: F841 - слухає /tf, поки існує
    deadline = time.monotonic() + 15.0      # реальний час: при RTF 0,3 це ~4,5 с симуляції
    while (not scans or len(found) < len(PAIRS)) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        for pair in PAIRS:
            if pair not in found and tf.can_transform(*pair, Time()):
                found[pair] = tf.lookup_transform(*pair, Time()).transform.translation
    node.destroy_node()
    rclpy.shutdown()

    scan = scans[0] if scans else NS(ranges=[], range_min=0.0, range_max=0.0)
    at_min = sum(1 for r in scan.ranges if r <= scan.range_min + 1e-3)
    valid = [r for r in scan.ranges if scan.range_min + 1e-3 < r < scan.range_max]
    ok = bool(valid) and at_min <= 0.9 * len(scan.ranges)   # інакше - збій gpu_lidar у ВМ
    print(f'OK /scan: {len(valid)} з {len(scan.ranges)} променів, найближча {min(valid):.2f} м'
          if ok else f'MISSING /scan: {len(scan.ranges)} променів, = range_min {at_min} '
                     '(немає скану або збій gpu_lidar: див. SIM_SOFTWARE_GL)')
    for parent, child in PAIRS:
        t = found.get((parent, child))
        print(f'OK TF {parent} -> {child} ({t.x:.2f}; {t.y:.2f}; {t.z:.2f})' if t
              else f'MISSING TF {parent} -> {child}')
        ok &= t is not None
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
