from PySide6.QtCore import Qt, QTimer, QUrl
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget


class RecordingWidget(QWidget):
    def __init__(self, recorder):
        super().__init__()
        self.recorder = recorder
        layout = QVBoxLayout(self)
        row = QHBoxLayout()
        self.toggle = QPushButton("Start Recording")
        self.toggle.clicked.connect(self.toggle_recording)
        self.open_button = QPushButton("Open log directory")
        self.open_button.clicked.connect(self.open_directory)
        self.status = QLabel()
        self.details = QLabel()
        self.details.setTextFormat(Qt.TextFormat.PlainText)
        self.details.setWordWrap(True)
        self.details.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        row.addWidget(self.toggle)
        row.addWidget(self.status, 1)
        row.addWidget(self.open_button)
        layout.addLayout(row)
        layout.addWidget(self.details)
        self.open_error = ""
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)
        self.refresh()

    def toggle_recording(self):
        self.open_error = ""
        if self.recorder.status().phase == "Recording":
            self.recorder.stop()
        else:
            self.recorder.start()
        self.refresh()

    def open_directory(self):
        directory = self.recorder.status().directory
        if directory and not QDesktopServices.openUrl(QUrl.fromLocalFile(str(directory))):
            self.open_error = f"Could not open {directory}"
            self.refresh()

    def refresh(self):
        state = self.recorder.status()
        active = state.phase == "Recording"
        self.toggle.setText("Stop Recording" if active else "Start Recording")
        self.toggle.setEnabled(state.phase != "Saving")
        self.open_button.setEnabled(state.directory is not None)
        label = "● Recording" if active else state.phase
        self.status.setStyleSheet("color: #ff7979; font-weight: bold" if active else "")
        self.status.setText("" if state.phase == "Ready" else
                            f"{label}   {state.elapsed:.2f} s   ·   {state.count:,} samples")
        details = "\n".join(filter(None, (str(state.directory) if state.directory else "",
                                          state.error, self.open_error)))
        self.details.setText(details)
        self.details.setVisible(bool(details))
