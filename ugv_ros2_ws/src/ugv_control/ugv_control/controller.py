import time

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ugv_interfaces.msg import TeleopCommand, ActuatorCommand

from .policy import Controller


class TeleopController(Node):
    def __init__(self):
        super().__init__("teleop_controller")
        defaults = dict(forward_limit=1., reverse_limit=1., steering_limit=1.,
                        throttle_slew=.5, steering_slew=2., watchdog_ms=200, forward_hz=50)
        self.policy = Controller(**{k: self.declare_parameter(k, v).value
                                    for k, v in defaults.items()})
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.create_publisher(ActuatorCommand, "/actuators/cmd", qos)
        self.create_subscription(TeleopCommand, "/teleop/cmd", self.receive, qos)
        self.create_timer(self.policy.period, self.forward, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive(self, msg):
        stamp = msg.header.stamp
        self.policy.receive(msg, bytes(msg.source_id), stamp.sec * 10**9 + stamp.nanosec,
                            time.time_ns(), time.monotonic())

    def forward(self):
        msg = ActuatorCommand()
        (msg.throttle, msg.steering, msg.enabled,
         msg.emergency_stop, msg.reset_stop) = self.policy.output(time.monotonic())
        msg.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = TeleopController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
