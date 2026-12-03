"""Run with Jazzy sourced and QT_QPA_PLATFORM=offscreen for headless testing."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
from threading import Event
import time
import unittest
from unittest.mock import patch

from PySide6.QtWidgets import QApplication
from PySide6.QtCore import QEvent, Qt, QTimer
from PySide6.QtTest import QTest
import rclpy
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from ugv_ground_station.ros_node import GroundStationNode
from ugv_ground_station.telemetry.imu_buffer import ImuBuffer
from ugv_ground_station.ui.imu_panel import ImuPanel
from ugv_ground_station.ui.recording_widget import RecordingWidget
from ugv_ground_station.telemetry.recording.recorder import Recorder


class NativeTest(unittest.TestCase):
    def test_actuator_status_clock_skew(self):
        from ugv_ground_station.command_link import CommandLink
        from ugv_interfaces.msg import ActuatorStatus

        rclpy.init()
        node = rclpy.create_node("status_clock_test")
        try:
            link = CommandLink(node)
            msg = ActuatorStatus()
            msg.calibrated = True
            msg.stamp.sec = 10
            with patch("ugv_ground_station.command_link.time_ns", return_value=10**10), \
                    patch("ugv_ground_station.command_link.monotonic", return_value=1.) as clock:
                msg.stamp.sec = 9
                msg.stamp.nanosec = 199_999_999
                link.status(msg)
                self.assertFalse(link.ready())
                self.assertEqual(link.feedback_stamp, -1)
                msg.stamp.nanosec = 200_000_000
                link.status(msg)
                self.assertEqual(link.feedback_stamp, 9_200_000_000)
                msg.stamp.nanosec = 459_000_000
                link.status(msg)
                self.assertTrue(link.ready())
                msg.stamp.sec = 10
                msg.stamp.nanosec = 800_000_001
                link.status(msg)
                self.assertEqual(link.feedback_stamp, 9_459_000_000)
                msg.stamp.nanosec = 13_400_000
                link.status(msg)
                self.assertTrue(link.ready())
                msg.stamp.nanosec = 800_000_000
                link.status(msg)
                self.assertEqual(link.feedback_stamp, 10**10 + 800_000_000)
                clock.return_value = 1.8
                self.assertFalse(link.ready())
                link.status(msg)
                self.assertFalse(link.ready())
        finally:
            node.destroy_node()
            rclpy.try_shutdown()

    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_dds_to_six_curves(self):
        topic = f"/test/native_{os.getpid()}/imu"
        rclpy.init(args=["--ros-args", "-r", "/imu/data_raw:=" + topic,
                         "-p", "clocks_synchronized:=true"])
        b = ImuBuffer()
        node = GroundStationNode(b)
        source = rclpy.create_node("imu_test_source", use_global_arguments=False)
        pub = source.create_publisher(Imu, topic, qos_profile_sensor_data)
        panel = ImuPanel(b)
        try:
            msg = Imu()
            msg.header.frame_id = "imu_test_link"
            for i, axis in enumerate("xyz"):
                setattr(msg.linear_acceleration, axis, 10.0 + i)
                setattr(msg.angular_velocity, axis, -0.1 * (i + 1))
            deadline = time.monotonic() + 8
            while b.snapshot().latest is None and time.monotonic() < deadline:
                msg.header.stamp = source.get_clock().now().to_msg()
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=.05)
            panel.refresh()
            self.assertEqual(panel.source.text(), "SYNTHETIC TEST")
            self.assertIsNotNone(b.snapshot().age_s)
            for display, values in ((panel.accel, (10, 11, 12)), (panel.gyro, (-.1, -.2, -.3))):
                for label, curve, value in zip(display.values, display.curves, values):
                    self.assertAlmostEqual(float(label.text()), value)
                    self.assertAlmostEqual(curve.getData()[1][-1], value)
            panel.pause.click()
            self.assertTrue(panel.pause.isChecked())
            panel.clear_history()
            self.assertFalse(b.snapshot().history)
            for curve in panel.accel.curves + panel.gyro.curves:
                self.assertIsNone(curve.getData()[1])
            panel.pause.click()
            time.sleep(.55)
            panel.refresh()
            self.assertEqual(panel.status.text(), "Stale data")
            self.assertEqual(panel.accel.values[0].text(), "—")
        finally:
            panel.close()
            source.destroy_node()
            node.destroy_node()
            rclpy.try_shutdown()

    def test_application_shutdown(self):
        name = f"shutdown_test_{os.getpid()}"
        rclpy.init()
        observer = rclpy.create_node("shutdown_observer")
        proc = subprocess.Popen([sys.executable, "-m", "ugv_ground_station.main",
                                 "--ros-args", "-r", "__node:=" + name])
        try:
            client = AsyncParameterClient(observer, name)
            self.assertTrue(client.wait_for_services(timeout_sec=30))
            ready = client.get_parameters(["clocks_synchronized"])
            rclpy.spin_until_future_complete(observer, ready, timeout_sec=5)
            self.assertIsNotNone(ready.result())
            self.assertIsNone(proc.poll())
            proc.send_signal(signal.SIGINT)
            self.assertEqual(proc.wait(timeout=6), 0)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
            observer.destroy_node()
            rclpy.try_shutdown()

    def test_recording_toggle_and_live_reception_during_export(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        exporting, release = Event(), Event()

        def slow_export(*args):
            exporting.set()
            if not release.wait(8):
                raise TimeoutError("Qt could not release the exporter")

        recorder = Recorder(tmp.name, exporter=slow_export)
        topic = f"/test/recording_{os.getpid()}/imu"
        rclpy.init(args=["--ros-args", "-r", "/imu/data_raw:=" + topic])
        buffer = ImuBuffer(capacity=4)
        node = GroundStationNode(buffer, recorder)
        source = rclpy.create_node("recording_test_source", use_global_arguments=False)
        publisher = source.create_publisher(Imu, topic, qos_profile_sensor_data)
        panel, controls = ImuPanel(buffer, 1), RecordingWidget(recorder)
        try:
            msg = Imu()
            msg.header.frame_id = "imu_test_link"
            panel.pause.click()
            controls.toggle.click()
            self.assertEqual(controls.toggle.text(), "Stop Recording")
            self.assertIn("● Recording", controls.status.text())
            deadline = time.monotonic() + 8
            while buffer.snapshot().count < 40 and time.monotonic() < deadline:
                msg.header.stamp = source.get_clock().now().to_msg()
                publisher.publish(msg)
                rclpy.spin_once(node, timeout_sec=.03)
                panel.clear_history()
            count = buffer.snapshot().count
            self.assertEqual(count, 40)
            controls.toggle.click()
            self.assertTrue(exporting.wait(2))
            self.assertFalse(controls.toggle.isEnabled())
            panel.pause.click()
            QTimer.singleShot(5, release.set)
            # Both event loops must still service live data during a stalled export.
            publisher.publish(msg)
            rclpy.spin_once(node, timeout_sec=.3)
            panel.refresh()
            self.assertGreater(buffer.snapshot().count, count)
            self.assertEqual(panel.source.text(), "SYNTHETIC TEST")
            QTest.qWait(30)
            self.assertTrue(release.is_set())
            recorder.close()
            controls.refresh()
            self.assertEqual(controls.toggle.text(), "Start Recording")
            self.assertTrue(controls.open_button.isEnabled())
            path = recorder.status().directory
            self.assertIn("Saved", controls.status.text())
            self.assertIn(str(path), controls.details.text())
            self.assertEqual(len((path / "imu_data.csv").read_text().splitlines()), count + 1)
            self.assertIn("Topic: " + topic, (path / "metadata.txt").read_text())
        finally:
            release.set()
            recorder.close()
            controls.close()
            panel.close()
            source.destroy_node()
            node.destroy_node()
            rclpy.try_shutdown()

    def test_close_window_finalizes_active_recording(self):
        from ugv_ground_station import main as station

        show_window = station.Launcher.show
        def record_and_close(window):
            show_window(window)
            window.open_tool("Telemetry")
            telemetry = window.windows["Telemetry"]
            window.open_tool("Teleoperation")
            window.open_tool("Telemetry")
            self.assertIs(window.windows["Telemetry"], telemetry)
            self.assertTrue(window.windows["Teleoperation"].isVisible())
            controls = window.windows["Teleoperation"]
            controls.showMaximized()
            controls.showNormal()
            controls.resize(640, 480)
            with controls.link.lock:
                controls.link.keyboard.enabled = True
                controls.link.keyboard.key("Space", True)
                controls.link.keyboard.key("W", True)
            self.app.sendEvent(controls, QEvent(QEvent.Type.WindowDeactivate))
            self.assertFalse(controls.link.keyboard.keys)
            self.assertFalse(controls.link.last[2])
            controls.showMinimized()
            window.open_tool("Teleoperation")
            self.assertFalse(controls.windowState() & Qt.WindowState.WindowMinimized)
            widget = telemetry.findChild(RecordingWidget)
            widget.toggle.click()
            telemetry.close()
            self.assertTrue(window.windows["Teleoperation"].isVisible())
            self.assertEqual(window.findChild(RecordingWidget).recorder.status().phase, "Recording")
            QTimer.singleShot(50, window.close)

        with tempfile.TemporaryDirectory() as tmp:
            with patch.object(station.Launcher, "show", record_and_close), \
                    patch.object(station, "QApplication", return_value=self.app):
                station.main(["--log-dir", tmp])
            directory, = Path(tmp).iterdir()
            self.assertIn("Received samples: 0", (directory / "metadata.txt").read_text())
            self.assertTrue((directory / "imu_combined.pdf").is_file())
