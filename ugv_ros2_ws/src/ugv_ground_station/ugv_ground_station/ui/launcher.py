import os
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import QApplication, QLabel, QPushButton, QVBoxLayout, QWidget
from .recording_widget import RecordingWidget


class Launcher(QWidget):
    def __init__(self, buffer, recorder, link, tools):
        super().__init__()
        self.setWindowTitle("UGV Ground Station")
        self.tools = tools
        self.windows = {}
        layout = QVBoxLayout(self)
        self.status = QLabel()
        layout.addWidget(self.status)
        for title in tools:
            button = QPushButton(title)
            button.clicked.connect(lambda checked=False, name=title: self.open_tool(name))
            layout.addWidget(button)
        layout.addWidget(RecordingWidget(recorder))
        exit_button = QPushButton("Exit")
        exit_button.clicked.connect(self.close)
        layout.addWidget(exit_button)

        def refresh():
            with link.lock:
                state = "Ready" if link.ready() else "Unavailable"
            self.status.setText(f"ROS domain {os.getenv('ROS_DOMAIN_ID', '0')}   ·   "
                                f"IMU {buffer.snapshot(0).status}   ·   Actuators {state}")
        self.timer = QTimer(self)
        self.timer.timeout.connect(refresh)
        self.timer.start(250)
        refresh()

    def open_tool(self, name):
        if name not in self.windows:
            self.windows[name] = self.tools[name]()
        tool = self.windows[name]
        tool.setWindowState(tool.windowState() & ~Qt.WindowState.WindowMinimized)
        tool.show()
        tool.raise_()
        tool.activateWindow()

    def closeEvent(self, event):
        for window in self.windows.values():
            window.close()
        QApplication.instance().quit()
        super().closeEvent(event)
