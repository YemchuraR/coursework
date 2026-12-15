#!/usr/bin/env python3

import signal

import rclpy
from rclpy.executors import ExternalShutdownException

from .flight_state import FlightState
from .flight_test_node import FlightTestNode


def main(args=None):
    rclpy.init(args=args)
    node = FlightTestNode()

    try:
        while (
            rclpy.ok()
            and node.state != FlightState.FINISHED
            and node.state != FlightState.ERROR
        ):
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Після Ctrl+C контекст ROS уже закрито, тому лог лише в консоль
        print("[flight_test] Interrupted, shutting down")
    finally:
        # Повторний Ctrl+C (термінал + ros2 launch) не повинен
        # переривати звільнення ресурсів вузла
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
