from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from .flight_state import FlightState
from .handlers import HANDLERS


class FlightTestNode(Node):
    GUIDED_MODE = 4
    LAND_MODE = 9

    def __init__(self):
        super().__init__("flight_test")
        self.state = FlightState.WAITING_FOR_SYSTEM
        self.request_in_progress = False
        self.status = None
        self.odometry = None
        # Висота точки старту за одометрією: висота польоту рахується від неї
        self.ground_z = None
        self.takeoff_started_at = None
        self._handlers = HANDLERS

        # Параметри задаються в config/mission_params.yaml (NFR-2)
        self.takeoff_altitude = self.declare_parameter(
            "takeoff_altitude", 2.0).value
        self.altitude_tolerance = self.declare_parameter(
            "altitude_tolerance", 0.15).value
        self.altitude_hold_time = self.declare_parameter(
            "altitude_hold_time", 2.0).value
        self.takeoff_timeout = self.declare_parameter(
            "takeoff_timeout", 30.0).value

        self.status_subscription = self.create_subscription(
            Status,
            "/ap/v1/status",
            self.status_callback,
            10,
        )
        self.odometry_subscription = self.create_subscription(
            Odometry,
            "/odometry",
            self.odometry_callback,
            10,
        )
        self.prearm_client = self.create_client(
            Trigger,
            "/ap/v1/prearm_check",
        )
        self.mode_client = self.create_client(
            ModeSwitch,
            "/ap/v1/mode_switch",
        )
        self.arm_client = self.create_client(
            ArmMotors,
            "/ap/v1/arm_motors",
        )
        self.takeoff_client = self.create_client(
            Takeoff,
            "/ap/v1/experimental/takeoff",
        )
        self.timer = self.create_timer(0.2, self.control_loop)
        self.get_logger().info("Flight test node started")
        self.get_logger().info(
            f"Takeoff altitude {self.takeoff_altitude:.2f} m "
            f"(+/- {self.altitude_tolerance:.2f} m), "
            f"timeout {self.takeoff_timeout:.0f} s"
        )
        self.get_logger().info("Waiting for ArduPilot and ROS services...")

    def status_callback(self, message):
        self.status = message

    def odometry_callback(self, message):
        self.odometry = message

    def now_sec(self):
        """Поточний час вузла, с (час симуляції при use_sim_time)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def relative_altitude(self):
        """Висота над точкою старту, м (None, якщо даних ще немає)."""
        if self.odometry is None or self.ground_z is None:
            return None
        return self.odometry.pose.pose.position.z - self.ground_z

    def services_ready(self):
        return (
            self.prearm_client.service_is_ready()
            and self.mode_client.service_is_ready()
            and self.arm_client.service_is_ready()
            and self.takeoff_client.service_is_ready()
        )

    def control_loop(self):
        handler = self._handlers.get(self.state)
        if handler is not None:
            handler.handle(self)

    def call_mode_switch(self, mode, callback):
        self.request_in_progress = True
        request = ModeSwitch.Request()
        request.mode = mode
        future = self.mode_client.call_async(request)
        future.add_done_callback(callback)
        self.get_logger().info(f"Requesting flight mode {mode}")

    def fail(self, message):
        self.get_logger().error(message)
        self.state = FlightState.ERROR
