#!/usr/bin/env python3
"""
Т1: LiDAR бачить перешкоди (не лише range_min) і ланцюжок TF map -> odom -> base_link -> base_scan.

Друкує рядки 'OK ...' / 'MISSING ...' для check_system.sh; код виходу 1 - є проблеми.
SIM_SLAM=0 - TF map -> odom не перевіряється.
"""
import math
import os
import sys
import time

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

TIMEOUT_SEC = 15.0  # реальний час: при RTF 0,3 це ~4,5 с часу симуляції
PAIRS = [('odom', 'base_link'), ('base_link', 'base_scan')]
if os.environ.get('SIM_SLAM', '1') == '1':
    PAIRS.insert(0, ('map', 'odom'))


def scan_report(scan):
    if scan is None:
        return False, 'немає повідомлень /scan'
    finite = [r for r in scan.ranges if math.isfinite(r)]
    at_min = sum(1 for r in finite if r <= scan.range_min + 1e-3)
    valid = [r for r in finite if scan.range_min + 1e-3 < r < scan.range_max]
    text = (f'променів {len(scan.ranges)}, валідних {len(valid)}, = range_min {at_min}'
            + (f', найближча перешкода {min(valid):.2f} м' if valid else ''))
    if at_min > 0.9 * len(scan.ranges):
        return False, text + ' (збій gpu_lidar: див. SIM_SOFTWARE_GL у start_sim.sh)'
    return bool(valid), text


def main():
    rclpy.init()
    # Час симуляції: штампи TF у ньому, інакше буфер вважатиме їх застарілими
    node = rclpy.create_node('check_sensors',
                             parameter_overrides=[Parameter('use_sim_time', value=True)])
    scans = []
    node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    found = {}
    deadline = time.monotonic() + TIMEOUT_SEC
    while (not scans or len(found) < len(PAIRS)) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        for pair in PAIRS:
            if pair not in found and tf_buffer.can_transform(*pair, Time()):
                found[pair] = tf_buffer.lookup_transform(*pair, Time()).transform.translation
    node.destroy_node()
    rclpy.shutdown()

    ok, text = scan_report(scans[0] if scans else None)
    print(f"{'OK' if ok else 'MISSING'} /scan: {text}")
    for parent, child in PAIRS:
        t = found.get((parent, child))
        print(f'OK TF {parent} -> {child} ({t.x:.2f}; {t.y:.2f}; {t.z:.2f})' if t
              else f'MISSING TF {parent} -> {child}')
        ok &= t is not None
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
