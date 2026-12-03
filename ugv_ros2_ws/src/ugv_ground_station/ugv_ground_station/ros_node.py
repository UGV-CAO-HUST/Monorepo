import time

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from .telemetry.imu_buffer import Measurement


class GroundStationNode(Node):
    def __init__(self, buffer, recorder=None):
        super().__init__("ugv_ground_station")
        self._buffer = buffer
        self._recorder = recorder
        self.declare_parameter("clocks_synchronized", False)
        subscription = self.create_subscription(Imu, "/imu/data_raw", self._receive, qos_profile_sensor_data)
        if recorder is not None:
            recorder.topic = subscription.topic_name

    def _receive(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        a, g = msg.linear_acceleration, msg.angular_velocity
        accel, gyro = (a.x, a.y, a.z), (g.x, g.y, g.z)
        frame = msg.header.frame_id
        received = (self._recorder.receive(stamp, frame, accel, gyro)
                    if self._recorder is not None else time.monotonic())
        transit = None
        if (stamp > 0 and self.get_parameter("clocks_synchronized").value
                and not self.get_parameter("use_sim_time").value):
            delay = self.get_clock().now().nanoseconds - stamp
            if delay >= 0:
                transit = delay / 1e9
        self._buffer.append(Measurement(received, stamp, frame, accel, gyro, transit))
