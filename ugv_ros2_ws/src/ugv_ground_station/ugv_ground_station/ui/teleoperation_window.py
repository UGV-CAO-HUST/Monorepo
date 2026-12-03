from time import monotonic
from ..status_limits import STATUS_TIMEOUT_S
from PySide6.QtCore import QEvent, Qt, QTimer
from PySide6.QtWidgets import (QApplication, QFormLayout, QLabel, QPushButton,
                               QSlider, QVBoxLayout, QWidget)


class TeleoperationWindow(QWidget):
    def __init__(self, link, hz, gamepad=None):
        super().__init__()
        self.setWindowTitle("UGV · Teleoperation")
        self.link = link
        layout = QVBoxLayout(self)
        self.status = QLabel()
        self.command = QLabel()
        self.keys = QLabel()
        self.feedback = QLabel()
        self.gamepad = gamepad
        self.pad = QLabel()
        for label in (self.status, self.keys, self.pad, self.command, self.feedback):
            label.setWordWrap(True)
            layout.addWidget(label)
        form = QFormLayout()
        for title, field, span_us in (("Throttle limit", "throttle_limit", 500),
                                      ("Steering limit", "steering_limit", 250)):
            slider = QSlider(Qt.Orientation.Horizontal)
            slider.setRange(0, 100)
            slider.setValue(round(getattr(link.keyboard, field) * 100))
            label = QLabel()
            self.limit(field, slider.value(), label, title, span_us)
            slider.valueChanged.connect(
                lambda value, f=field, l=label, t=title, span=span_us: self.limit(f, value, l, t, span))
            form.addRow(label, slider)
        layout.addLayout(form)
        self.enable = QPushButton("Enable teleoperation")
        self.enable.clicked.connect(self.toggle)
        layout.addWidget(self.enable)
        stop = QPushButton("EMERGENCY STOP   ·   Esc")
        stop.setStyleSheet("background: #982d34; color: white; font-weight: bold; padding: 12px")
        stop.clicked.connect(self.emergency)
        layout.addWidget(stop)
        self.reset = QPushButton("Reset stop with controls released")
        self.reset.clicked.connect(self.reset_stop)
        layout.addWidget(self.reset)
        # Keep the compact tool readable on launch while still allowing it to grow.
        self.setMinimumSize(600, 780)
        self.resize(600, 780)
        self.held = set()
        if gamepad is not None:
            gamepad.window_active = self.isActiveWindow
        self.pad.setVisible(gamepad is not None)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.setInterval(round(1000 / hz))
        QApplication.instance().installEventFilter(self)

    def limit(self, field, value, label, title, span_us):
        with self.link.lock:
            setattr(self.link.keyboard, field, value / 100)
        label.setText(f"{title} {value}% (±{value * span_us / 100:g} µs)")

    def toggle(self):
        with self.link.lock:
            k = self.link.keyboard
            if k.enabled:
                self.link.disable()
            elif self.link.ready() and not (self.held or k.stop or k.reset):
                k.enabled = True
        self.refresh()

    def emergency(self):
        with self.link.lock:
            self.link.keyboard.emergency()
            self.link.publish()
        self.refresh()

    def reset_stop(self):
        with self.link.lock:
            if (not self.held and self.link.feedback and self.link.feedback.emergency_stop
                    and monotonic() - self.link.received < STATUS_TIMEOUT_S):
                self.link.keyboard.request_reset()
                self.link.publish()

    def eventFilter(self, obj, event):
        if not self.isActiveWindow() or event.type() not in (QEvent.Type.KeyPress, QEvent.Type.KeyRelease):
            return False
        keys = {Qt.Key.Key_W: "W", Qt.Key.Key_A: "A", Qt.Key.Key_S: "S",
                Qt.Key.Key_D: "D", Qt.Key.Key_Space: "Space", Qt.Key.Key_Escape: "Esc"}
        key = keys.get(event.key())
        if not key:
            return False
        if not event.isAutoRepeat():
            down = event.type() == QEvent.Type.KeyPress
            if down:
                self.held.add(key)
            else:
                self.held.discard(key)
            with self.link.lock:
                if key == "Esc" and down:
                    self.emergency()
                else:
                    self.link.keyboard.key(key, down)
                    if key == "Space" and not down:
                        self.link.publish()
        return True

    def event(self, event):
        if hasattr(self, "held") and (event.type() in (QEvent.Type.WindowDeactivate, QEvent.Type.Hide)
                or event.type() == QEvent.Type.WindowStateChange and self.isMinimized()):
            self.held.clear()
            self.link.disable()
        return super().event(event)

    def showEvent(self, event):
        self.timer.start()
        self.refresh()
        super().showEvent(event)

    def hideEvent(self, event):
        self.timer.stop()
        super().hideEvent(event)

    def refresh(self):
        with self.link.lock:
            k, f = self.link.keyboard, self.link.feedback
            ticks = self.link.publications
            hz = (len(ticks)-1)/(ticks[-1]-ticks[0]) if len(ticks)>1 and ticks[-1]>ticks[0] else 0
            age = monotonic() - self.link.received
            arrival = self.link.last_status_arrival
            if arrival is None:
                status = "Waiting for /actuators/status in this app"
            elif monotonic() - arrival >= STATUS_TIMEOUT_S:
                status = f"Last /actuators/status received {monotonic() - arrival:.1f} s ago"
            elif age >= STATUS_TIMEOUT_S and self.link.status_rejection:
                status = self.link.status_rejection
            else:
                status = f"Connected · feedback {age*1000:.0f} ms old"
            self.status.setText(status)
            self.enable.setEnabled(k.enabled or self.link.ready() and not (k.stop or k.reset))
            self.enable.setText("Disable teleoperation" if k.enabled else "Enable teleoperation")
            self.keys.setText("   ".join(f"[{v}]" if v in self.held else v for v in ("W","A","S","D"))
                              + ("    Dead-man held" if "Space" in self.held else "    Hold Space to drive"))
            if self.gamepad is not None:
                pad = self.gamepad.state
                if pad.connected:
                    m = self.gamepad.mapping
                    held = (f"{m.deadman} held" + ("" if k.pad_centered else " · centre controls")
                            if k.pad is not None else f"Hold {m.deadman} to drive")
                    self.pad.setText(f"Gamepad: {pad.name}   ·   {held}\n{m.help()}")
                else:
                    self.pad.setText(f"Gamepad: {self.gamepad.status}")
            self.command.setText(f"Command   throttle {self.link.last[0]:+.2f}   steering {self.link.last[1]:+.2f}"
                                 f"   ·   {hz:.1f} Hz" + ("   ·   STOP requested" if k.stop else ""))
            self.reset.setEnabled(bool(age < STATUS_TIMEOUT_S and f and f.emergency_stop and not self.held))
            if age >= STATUS_TIMEOUT_S:
                self.feedback.setText("Applied PWM and safety state unavailable")
            else:
                state = "STOP latched" if f.emergency_stop else "Armed" if f.armed else "Disarmed"
                self.feedback.setText(f"{state} · watchdog {'expired' if f.watchdog else 'healthy'}"
                                      f" · calibration {'ready' if f.calibrated else 'required'}\n"
                                      f"MCU applied   throttle {f.throttle:+.2f} ({f.esc_pwm_us} µs)"
                                      f"   steering {f.steering:+.2f} ({f.steering_pwm_us} µs)")
