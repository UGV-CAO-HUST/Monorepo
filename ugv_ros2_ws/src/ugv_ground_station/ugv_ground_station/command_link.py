from collections import deque
from threading import RLock
from time import monotonic, time_ns
from uuid import uuid4

from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ugv_interfaces.msg import TeleopCommand, ActuatorStatus
from .teleoperation import Keyboard


from .status_limits import STATUS_STAMP_TOLERANCE_NS, STATUS_TIMEOUT_MS, STATUS_TIMEOUT_S  # noqa: F401


class CommandLink:
    def __init__(self, node):
        self.node = node
        self.lock = RLock()
        self.keyboard = Keyboard()
        self.source = list(uuid4().bytes)
        self.feedback = None
        self.received = float("-inf")
        self.feedback_stamp = -1
        self.last_status_arrival = None
        self.status_rejection = ""
        self.publications = deque(maxlen=50)
        self.last = (0., 0., False, False, False)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = node.create_publisher(TeleopCommand, "/teleop/cmd", qos)
        node.create_subscription(ActuatorStatus, "/actuators/status", self.status, qos)
        hz = node.declare_parameter("command_hz", 50).value
        if not 1 <= hz <= 200:
            raise ValueError("command_hz must be in 1..200")
        node.create_timer(1 / hz, self.publish, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def status(self, msg):
        stamp = msg.stamp.sec * 10**9 + msg.stamp.nanosec
        age = time_ns() - stamp
        with self.lock:
            self.last_status_arrival = monotonic()
            if age < -STATUS_STAMP_TOLERANCE_NS:
                self.status_rejection = f"STM32 timestamp is {-age / 1e6:.1f} ms ahead of the laptop"
                return
            if age > STATUS_STAMP_TOLERANCE_NS:
                self.status_rejection = f"STM32 status arrived {age / 1e6:.0f} ms old (limit {STATUS_TIMEOUT_MS} ms)"
                return
            if stamp <= self.feedback_stamp:
                self.status_rejection = "STM32 status timestamp has not advanced"
                return
            self.status_rejection = ""
            self.feedback_stamp = stamp
            lost_arm = (self.keyboard.deadman and self.feedback
                        and self.feedback.armed and not msg.armed)
            # A future timestamp must never extend the freshness window past receipt.
            self.feedback, self.received = msg, monotonic() - max(age, 0) / 1e9
            if msg.emergency_stop or msg.watchdog or not msg.calibrated or lost_arm:
                self.keyboard.disable()
            if not msg.emergency_stop:
                self.keyboard.reset = False

    def ready(self):
        f = self.feedback
        return (monotonic() - self.received < STATUS_TIMEOUT_S and f.calibrated
                and not f.watchdog and not f.emergency_stop)

    def publish(self):
        with self.lock:
            if not self.ready():
                self.keyboard.disable()
            self.last = self.keyboard.command(self.ready() and self.feedback.armed)
            msg = TeleopCommand()
            msg.source_id = self.source
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.throttle, msg.steering, msg.enabled, msg.emergency_stop, msg.reset_stop = self.last
            self.pub.publish(msg)
            self.publications.append(monotonic())

    def disable(self):
        with self.lock:
            self.keyboard.disable()
            self.publish()
