#!/usr/bin/env python3
"""Перевірка ланцюжка TF: пари 'батьківський дочірній' з аргументів.

Приклад: check_tf.py map odom odom base_link base_link base_scan
Друкує по рядку на пару (OK/MISSING); код виходу 1, якщо хоч однієї немає.
"""
import sys
import time

import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

# Реальний час очікування: при RTF 0.3 це ~4.5 с часу симуляції,
# чого досить для TF, які публікуються з частотою >= 10 Гц
TIMEOUT_SEC = 15.0


def main():
    args = sys.argv[1:]
    if not args or len(args) % 2:
        print('usage: check_tf.py PARENT CHILD [PARENT CHILD ...]')
        return 2
    pairs = list(zip(args[0::2], args[1::2]))

    rclpy.init()
    # Час симуляції: штампи TF у ньому, інакше буфер вважатиме їх застарілими
    node = rclpy.create_node(
        'check_tf', parameter_overrides=[Parameter('use_sim_time', value=True)])
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)

    found = {}
    deadline = time.monotonic() + TIMEOUT_SEC
    while len(found) < len(pairs) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        for parent, child in pairs:
            if (parent, child) in found:
                continue
            if tf_buffer.can_transform(parent, child, Time()):
                t = tf_buffer.lookup_transform(parent, child, Time()).transform.translation
                found[(parent, child)] = (t.x, t.y, t.z)

    node.destroy_node()
    rclpy.shutdown()

    for parent, child in pairs:
        if (parent, child) in found:
            x, y, z = found[(parent, child)]
            print(f'OK {parent} -> {child} ({x:.2f}; {y:.2f}; {z:.2f})')
        else:
            print(f'MISSING {parent} -> {child}')
    return 0 if len(found) == len(pairs) else 1


if __name__ == '__main__':
    sys.exit(main())
