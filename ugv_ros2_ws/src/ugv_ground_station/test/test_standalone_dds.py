"""Loopback of the ROS-free DDS transport used by the portable Windows build."""
import time
import unittest

try:
    import cyclonedds  # noqa: F401
except ImportError:
    cyclonedds = None


@unittest.skipIf(cyclonedds is None, "cyclonedds not installed")
class StandaloneDdsTest(unittest.TestCase):
    def test_imu_and_teleop_loopback(self):
        from ugv_ground_station.dds.node import DdsNode, SENSOR_DATA, best_effort
        from ugv_ground_station.dds.ros_types import ActuatorStatus, Header, Imu, TeleopCommand, Vector3, time_from_ns
        from ugv_ground_station.dds.station import CommandLink, ImuSubscriber
        from ugv_ground_station.telemetry.imu_buffer import ImuBuffer
        station, rover, buffer = DdsNode(97), DdsNode(97), ImuBuffer()
        ImuSubscriber(station, buffer)
        link = CommandLink(station)
        imu = rover.create_publisher(Imu, "/imu/data_raw", SENSOR_DATA)
        status = rover.create_publisher(ActuatorStatus, "/actuators/status", best_effort(1))
        commands = []
        rover.create_subscription(TeleopCommand, "/teleop/cmd", commands.append, best_effort(1))

        def tick():
            now = time_from_ns(time.time_ns())
            imu.write(Imu(header=Header(stamp=now, frame_id="imu_link"), linear_acceleration=Vector3(0, 0, 9.8)))
            status.write(ActuatorStatus(stamp=now, calibrated=True, armed=bool(commands and commands[-1].enabled)))
        rover.create_timer(.02, tick)
        station.start()
        rover.start()

        def until(predicate):
            deadline = time.monotonic() + 5
            while not predicate() and time.monotonic() < deadline:
                time.sleep(.02)
            self.assertTrue(predicate())
        try:
            until(link.ready)
            with link.lock:
                link.keyboard.enabled = True
                link.keyboard.key("Space", True)
            until(lambda: link.feedback.armed)
            with link.lock:
                link.keyboard.key("W", True)
            until(lambda: commands[-1].throttle > 0)
            self.assertEqual(buffer.snapshot(0).status, "Receiving data")
        finally:
            station.shutdown()
            rover.shutdown()


if __name__ == "__main__":
    unittest.main()
