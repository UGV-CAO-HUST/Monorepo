"""IMU subscriber and teleoperation link on plain DDS (no rclpy).

Behaviour mirrors ``ros_node.GroundStationNode`` and ``command_link.CommandLink``.
"""
from collections import deque
from threading import RLock
from time import monotonic, time_ns
from uuid import uuid4

from ..telemetry.imu_buffer import Measurement
from ..status_limits import STATUS_STAMP_TOLERANCE_NS, STATUS_TIMEOUT_MS, STATUS_TIMEOUT_S
from ..teleoperation import Keyboard
from .node import SENSOR_DATA, best_effort
from .ros_types import ActuatorStatus, Header, Imu, TeleopCommand, time_from_ns


class ImuSubscriber:
    def __init__(self, node, buffer, recorder=None, topic="/imu/data_raw", clocks_synchronized=False):
        self._buffer = buffer
        self._recorder = recorder
        self._sync = clocks_synchronized
        node.create_subscription(Imu, topic, self._receive, SENSOR_DATA)
        if recorder is not None:
            recorder.topic = topic

    def _receive(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        a, g = msg.linear_acceleration, msg.angular_velocity
        accel, gyro = (a.x, a.y, a.z), (g.x, g.y, g.z)
        frame = msg.header.frame_id
        received = (self._recorder.receive(stamp, frame, accel, gyro)
                    if self._recorder is not None else monotonic())
        transit = None
        if stamp > 0 and self._sync:
            delay = time_ns() - stamp
            if delay >= 0:
                transit = delay / 1e9
        self._buffer.append(Measurement(received, stamp, frame, accel, gyro, transit))


class CommandLink:
    def __init__(self, node, command_hz=50):
        if not 1 <= command_hz <= 200:
            raise ValueError("command_hz must be in 1..200")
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
        qos = best_effort(1)
        self.pub = node.create_publisher(TeleopCommand, "/teleop/cmd", qos)
        node.create_subscription(ActuatorStatus, "/actuators/status", self.status, qos)
        node.create_timer(1 / command_hz, self.publish)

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
            throttle, steering, enabled, stop, reset = self.last
            msg = TeleopCommand(header=Header(stamp=time_from_ns(time_ns())), source_id=self.source,
                                throttle=throttle, steering=steering, enabled=enabled,
                                emergency_stop=stop, reset_stop=reset)
            self.pub.write(msg)
            self.publications.append(monotonic())

    def disable(self):
        with self.lock:
            self.keyboard.disable()
            self.publish()
