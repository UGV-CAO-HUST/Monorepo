import time

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (QFrame, QGridLayout, QHBoxLayout, QLabel,
                               QPushButton, QSpinBox, QVBoxLayout, QWidget)
import pyqtgraph as pg

from ..telemetry.imu_buffer import MAX_WINDOW_S, STALE_S

AXES = (("X", "#ff7979"), ("Y", "#62db9e"), ("Z", "#77acff"))


class VectorDisplay(QFrame):
    def __init__(self, name, units):
        super().__init__()
        self.setObjectName("card")
        layout = QVBoxLayout(self)
        title = QLabel(name)
        title.setObjectName("section")
        layout.addWidget(title)
        self.values = []
        for axis, color in AXES:
            row = QHBoxLayout()
            label = QLabel(axis)
            label.setStyleSheet(f"color: {color}; font-weight: bold;")
            value = QLabel("—")
            value.setObjectName("number")
            row.addWidget(label)
            row.addStretch()
            row.addWidget(value)
            row.addWidget(QLabel(units))
            layout.addLayout(row)
            self.values.append(value)
        self.plot = pg.PlotWidget(background="#121b24")
        self.plot.setLabel("bottom", "Reception time", units="s")
        self.plot.setLabel("left", name, units=units)
        self.plot.getAxis("left").enableAutoSIPrefix(False)
        self.plot.showGrid(x=True, y=True, alpha=0.2)
        self.plot.addLegend(offset=(10, 5))
        self.plot.setMouseEnabled(x=False, y=False)
        self.plot.enableAutoRange(axis="y")
        self.curves = [self.plot.plot(name=axis, pen=pg.mkPen(color, width=2), connect="finite")
                       for axis, color in AXES]
        layout.addWidget(self.plot, 1)

    def draw(self, samples, field, now, window, current):
        self.plot.setXRange(-window, 0, padding=0)
        x = []
        channels = [[], [], []]
        previous = None
        for sample in samples:
            if previous is not None and sample.received - previous >= STALE_S:
                x.append(sample.received - now)
                for channel in channels:
                    channel.append(float("nan"))
            previous = sample.received
            x.append(sample.received - now)
            for series, value in zip(channels, getattr(sample, field)):
                series.append(value)
        for curve, channel in zip(self.curves, channels):
            curve.setData(x, channel)
        for i, label in enumerate(self.values):
            label.setText("—" if current is None else f"{getattr(current, field)[i]: .3f}")


def metric(value, scale, unit):
    return "—" if value is None else f"{value * scale:.1f} {unit}"


class ImuPanel(QWidget):
    def __init__(self, buffer, refresh_hz=30):
        super().__init__()
        self.buffer = buffer
        layout = QVBoxLayout(self)
        top = QHBoxLayout()
        self.status = QLabel("Waiting for data")
        self.status.setObjectName("section")
        self.source = QLabel()
        self.source.setTextFormat(Qt.TextFormat.PlainText)
        top.addWidget(self.status)
        top.addWidget(self.source)
        top.addStretch()
        top.addWidget(QLabel("History"))
        self.window = QSpinBox()
        self.window.setRange(1, MAX_WINDOW_S)
        self.window.setValue(10)
        self.window.setSuffix(" s")
        top.addWidget(self.window)
        self.pause = QPushButton("Pause")
        self.pause.setCheckable(True)
        self.pause.toggled.connect(self.toggle_pause)
        top.addWidget(self.pause)
        clear = QPushButton("Clear history")
        clear.clicked.connect(self.clear_history)
        top.addWidget(clear)
        layout.addLayout(top)
        displays = QHBoxLayout()
        self.accel = VectorDisplay("Linear acceleration", "m/s²")
        self.gyro = VectorDisplay("Angular velocity", "rad/s")
        displays.addWidget(self.accel)
        displays.addWidget(self.gyro)
        layout.addLayout(displays, 1)
        diagnostics = QGridLayout()
        self.metrics = []
        for i, name in enumerate(("Messages", "RX rate", "Last reception", "Arrival jitter", "Measurement age")):
            diagnostics.addWidget(QLabel(name), 0, i)
            label = QLabel("—")
            diagnostics.addWidget(label, 1, i)
            self.metrics.append(label)
        layout.addLayout(diagnostics)
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.refresh)
        self.timer.setInterval(round(1000 / refresh_hz))

    def showEvent(self, event):
        self.timer.start()
        super().showEvent(event)

    def hideEvent(self, event):
        self.timer.stop()
        super().hideEvent(event)

    def toggle_pause(self, paused):
        self.pause.setText("Resume" if paused else "Pause")
        if not paused:
            self.refresh()

    def clear_history(self):
        self.buffer.clear_history()
        for display in (self.accel, self.gyro):
            for curve in display.curves:
                curve.clear()

    def refresh(self):
        now = time.monotonic()
        window = self.window.value()
        snapshot = self.buffer.snapshot(window, now)
        paused = self.pause.isChecked()
        self.status.setText(snapshot.status + ("  ·  Display paused" if paused else ""))
        latest = snapshot.latest
        source = latest.frame if latest else ""
        if not paused:
            self.source.setText("SYNTHETIC TEST" if source == "imu_test_link" else source)
        for label, value in zip(self.metrics, (str(snapshot.count), metric(snapshot.hz, 1, "Hz"),
                metric(snapshot.last_rx_s, 1000, "ms"), metric(snapshot.jitter_s, 1000, "ms"),
                metric(snapshot.age_s, 1000, "ms"))):
            label.setText(value)
        if not paused:
            current = latest if snapshot.status == "Receiving data" else None
            self.accel.draw(snapshot.history, "acceleration", now, window, current)
            self.gyro.draw(snapshot.history, "angular_velocity", now, window, current)
