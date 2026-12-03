"""Integration test using an isolated test topic, a real bag, and the desktop subscriber."""
from pathlib import Path
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest

from PySide6.QtWidgets import QApplication
import rclpy

from ugv_ground_station.ros_node import GroundStationNode
from ugv_ground_station.telemetry.imu_buffer import ImuBuffer
from ugv_ground_station.ui.imu_panel import ImuPanel


def stop(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            raise


class ReplayTest(unittest.TestCase):
    def test_record_interrupt_and_replay(self):
        app = QApplication.instance() or QApplication([])
        topic = f"/test/bag_{os.getpid()}/imu"
        script = Path(__file__).resolve().parents[4] / "scripts/synthetic_imu.py"
        rclpy.init(args=["--ros-args", "-r", "/imu/data_raw:=" + topic])
        buffer = ImuBuffer()
        node = GroundStationNode(buffer)
        panel = ImuPanel(buffer)

        def receive(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.05)
                app.processEvents()
            return buffer.snapshot()

        try:
            with tempfile.TemporaryDirectory() as tmp:
                bag = str(Path(tmp) / "imu")
                source = subprocess.Popen([sys.executable, str(script), "--ros-args", "-r",
                                           "/test/imu/data_raw:=" + topic])
                try:
                    record = subprocess.Popen(["ros2", "bag", "record", "-o", bag, topic])
                    try:
                        live = receive(5)
                        self.assertGreater(live.count, 25)
                        self.assertIsNone(live.age_s)
                    finally:
                        stop(record)
                    self.assertEqual(record.returncode, 0)
                finally:
                    stop(source)
                # Drain in-flight messages and wait for the stream timeout.
                stopped = receive(2.5)
                self.assertEqual(stopped.status, "Disconnected")
                stamps = {s.stamp_ns for s in stopped.history}
                player = subprocess.Popen(["ros2", "bag", "play", bag])
                try:
                    replay = receive(2.5)
                    self.assertGreater(replay.count, stopped.count)
                    self.assertEqual(replay.status, "Receiving data")
                    self.assertIn(replay.latest.stamp_ns, stamps)
                    panel.refresh()
                    self.assertEqual(panel.source.text(), "SYNTHETIC TEST")
                    self.assertEqual(panel.accel.values[2].text().strip(),
                                     f"{replay.latest.acceleration[2]:.3f}")
                finally:
                    stop(player)
        finally:
            panel.close()
            node.destroy_node()
            rclpy.try_shutdown()
