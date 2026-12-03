"""Jazzy software loopback. The feedback fixture represents no physical actuators."""
import time
import unittest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ugv_control.controller import TeleopController
from ugv_ground_station.command_link import CommandLink
from ugv_interfaces.msg import ActuatorCommand, ActuatorStatus


class CommandTopicsTest(unittest.TestCase):
    def test_motion_stop_and_reset(self):
        rclpy.init()
        executor = SingleThreadedExecutor()
        controller = TeleopController()
        laptop = rclpy.create_node("test_station")
        fixture = rclpy.create_node("test_mcu")
        link = CommandLink(laptop)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        status = fixture.create_publisher(ActuatorStatus, "/actuators/status", qos)
        received = []
        fixture.create_subscription(ActuatorCommand, "/actuators/cmd", received.append, qos)
        for node in (fixture, controller, laptop):
            executor.add_node(node)
        def until(predicate):
            deadline = time.monotonic() + 5
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.02)
            self.assertTrue(predicate())

        def feedback():
            msg = ActuatorStatus()
            msg.stamp = fixture.get_clock().now().to_msg()
            msg.calibrated = True
            msg.armed = bool(received and received[-1].enabled)
            msg.emergency_stop = bool(received and received[-1].emergency_stop)
            status.publish(msg)
        fixture.create_timer(.05, feedback)
        try:
            until(lambda: bool(received and link.ready()))
            link.keyboard.enabled = True
            link.keyboard.key("Space", True)
            until(lambda: link.feedback.armed)
            link.keyboard.key("W", True)
            until(lambda: received[-1].throttle > 0)
            link.keyboard.emergency()
            until(lambda: link.feedback.emergency_stop)
            self.assertFalse(received[-1].enabled)
            self.assertEqual(received[-1].throttle, 0.)
            link.keyboard.request_reset()
            until(lambda: not link.feedback.emergency_stop)
            self.assertFalse(received[-1].enabled)
        finally:
            executor.shutdown()
            for node in (fixture, controller, laptop):
                node.destroy_node()
            rclpy.shutdown()
