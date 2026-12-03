import argparse
from pathlib import Path
import signal
import sys
import threading

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

from .ros_node import GroundStationNode
from .command_link import CommandLink
from .ui.launcher import Launcher
from .ui.teleoperation_window import TeleoperationWindow
from .ui.gamepad_poller import GamepadPoller
from .gamepad import Mapping
from .telemetry.imu_buffer import ImuBuffer
from .telemetry.recording.recorder import Recorder
from .ui.imu_panel import ImuPanel
from .ui.main_window import MainWindow
from .ui.recording_widget import RecordingWidget


def main(args=None):
    argv = sys.argv[1:] if args is None else args
    parser = argparse.ArgumentParser(description="UGV Ground Station")
    parser.add_argument("--log-dir", type=Path, default=Path.home() / "ugv_ground_station" / "logs",
                        help="parent directory for timestamped recordings (default: %(default)s)")
    parser.add_argument("--refresh-hz", type=int, choices=range(1, 121), default=30,
                        metavar="1..120")
    parser.add_argument("--gamepad-throttle", choices=("triggers", "stick"), default="triggers",
                        help="gamepad throttle: RT/LT triggers or left stick (default: %(default)s)")
    parser.add_argument("--no-gamepad", action="store_true", help="disable gamepad input")
    options = parser.parse_args(remove_ros_args(["ground_station", *argv])[1:])
    app = QApplication(["UGV Ground Station"])
    buffer = ImuBuffer()
    recorder = Recorder(options.log_dir)
    app.aboutToQuit.connect(recorder.stop)
    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    node = GroundStationNode(buffer, recorder)
    link = CommandLink(node)
    app.aboutToQuit.connect(link.disable)
    gamepad = None if options.no_gamepad else GamepadPoller(link, Mapping(throttle=options.gamepad_throttle))
    if gamepad is not None:
        app.aboutToQuit.connect(gamepad.stop)
    def telemetry():
        return MainWindow([("IMU", ImuPanel(buffer, options.refresh_hz))], RecordingWidget(recorder))
    window = Launcher(buffer, recorder, link, {
        "Telemetry": telemetry, "Teleoperation": lambda: TeleoperationWindow(link, options.refresh_hz, gamepad)})
    app.setStyleSheet(MainWindow.STYLE)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    failure = []

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
        except Exception as exc:
            failure.append(exc)

    worker = threading.Thread(target=spin, name="ros-executor")
    stopping = threading.Event()
    old_handlers = {sig: signal.signal(sig, lambda *_: stopping.set())
                    for sig in (signal.SIGINT, signal.SIGTERM)}
    worker.start()
    watchdog = QTimer()
    watchdog.timeout.connect(lambda: app.quit() if stopping.is_set() or not worker.is_alive() else None)
    watchdog.start(100)
    try:
        window.show()
        window.open_tool("Teleoperation")
        app.exec()
    except KeyboardInterrupt:
        pass
    finally:
        recorder.stop()
        executor.shutdown()
        worker.join()
        node.destroy_node()
        rclpy.try_shutdown()
        recorder.close()
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
    if failure:
        raise failure[0]


if __name__ == "__main__":
    main()
