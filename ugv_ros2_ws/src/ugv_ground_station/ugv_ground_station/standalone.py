"""Ground station entry point that needs neither ROS 2 nor a system Python.

It speaks DDS directly (Cyclone DDS), using the ROS 2 topic and type names, so it
interoperates with the rover's ROS 2 Jazzy graph on the same LAN and domain.
"""
import argparse
import os
from pathlib import Path
import signal
import sys
import traceback

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication, QMessageBox

from .dds.node import DdsNode
from .dds.station import CommandLink, ImuSubscriber
from .telemetry.imu_buffer import ImuBuffer
from .telemetry.recording.recorder import Recorder
from .ui.imu_panel import ImuPanel
from .ui.launcher import Launcher
from .ui.main_window import MainWindow
from .ui.recording_widget import RecordingWidget
from .ui.teleoperation_window import TeleoperationWindow
from .ui.gamepad_poller import GamepadPoller
from .gamepad import Mapping


def parse(argv):
    env_domain = int(os.getenv("ROS_DOMAIN_ID", "0") or 0)
    parser = argparse.ArgumentParser(description="UGV Ground Station (standalone DDS build)")
    parser.add_argument("--log-dir", type=Path, default=Path.home() / "ugv_ground_station" / "logs",
                        help="parent directory for timestamped recordings (default: %(default)s)")
    parser.add_argument("--refresh-hz", type=int, choices=range(1, 121), default=30, metavar="1..120")
    parser.add_argument("--gamepad-throttle", choices=("triggers", "stick"), default="triggers",
                        help="gamepad throttle: RT/LT triggers or left stick (default: %(default)s)")
    parser.add_argument("--no-gamepad", action="store_true", help="disable gamepad input")
    parser.add_argument("--domain-id", type=int, default=env_domain,
                        help="ROS/DDS domain id, same as ROS_DOMAIN_ID on the rover (default: %(default)s)")
    parser.add_argument("--interface", default=os.getenv("UGV_DDS_INTERFACE"),
                        help="network interface name or IP to use (e.g. Wi-Fi or 192.168.1.20)")
    parser.add_argument("--peer", action="append", default=[],
                        help="unicast peer IP (the SBC) when multicast discovery is blocked; repeatable")
    parser.add_argument("--imu-topic", default="/imu/data_raw")
    parser.add_argument("--command-hz", type=int, default=50, metavar="1..200")
    parser.add_argument("--clocks-synchronized", action="store_true",
                        help="show transit delay (only if PC and rover clocks are NTP-synchronised)")
    parser.add_argument("--self-test", action="store_true",
                        help="open every window, run DDS for 3 s, then exit 0 (packaging smoke test)")
    return parser.parse_args(argv)


def run(argv):
    options = parse(argv)
    os.environ["ROS_DOMAIN_ID"] = str(options.domain_id)   # shown in the launcher status line
    app = QApplication(["UGV Ground Station"])
    buffer = ImuBuffer()
    recorder = Recorder(options.log_dir)
    app.aboutToQuit.connect(recorder.stop)
    node = DdsNode(options.domain_id, options.interface, options.peer)
    ImuSubscriber(node, buffer, recorder, options.imu_topic, options.clocks_synchronized)
    link = CommandLink(node, options.command_hz)
    app.aboutToQuit.connect(link.disable)
    gamepad = None if options.no_gamepad else GamepadPoller(link, Mapping(throttle=options.gamepad_throttle))
    if gamepad is not None:
        app.aboutToQuit.connect(gamepad.stop)

    def telemetry():
        return MainWindow([("IMU", ImuPanel(buffer, options.refresh_hz))], RecordingWidget(recorder))
    window = Launcher(buffer, recorder, link, {
        "Telemetry": telemetry, "Teleoperation": lambda: TeleoperationWindow(link, options.refresh_hz, gamepad)})
    app.setStyleSheet(MainWindow.STYLE)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    node.start()
    watchdog = QTimer()
    watchdog.timeout.connect(lambda: app.quit() if not node.alive() else None)
    watchdog.start(100)
    if options.self_test:
        for name in ("Telemetry", "Teleoperation"):
            QTimer.singleShot(300, lambda name=name: window.open_tool(name))
        QTimer.singleShot(3000, window.close)
    try:
        window.show()
        window.open_tool("Teleoperation")
        app.exec()
    finally:
        recorder.stop()
        node.shutdown()
        recorder.close()
    if node.failure:
        raise node.failure
    if options.self_test:
        print(f"SELF-TEST OK: domain {options.domain_id}, commands sent {len(link.publications)}", flush=True)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    try:
        run(argv)
    except SystemExit:
        raise
    except Exception:
        detail = traceback.format_exc()
        log = Path.home() / "ugv_ground_station" / "error.log"
        try:
            log.parent.mkdir(parents=True, exist_ok=True)
            log.write_text(detail, encoding="utf-8")
        except OSError:
            pass
        if sys.stderr:
            print(detail, file=sys.stderr)
        app = QApplication.instance() or QApplication([])
        QMessageBox.critical(None, "UGV Ground Station", f"Lỗi khởi động / Startup error:\n\n{detail}\n\nLog: {log}")
        sys.exit(1)


if __name__ == "__main__":
    main()
