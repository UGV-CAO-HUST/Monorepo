"""Feeds gamepad input into the command link on the Qt thread.

Safety rules follow the keyboard: driving, enabling and resetting only while the
Teleoperation window is the active window; the stop button works at any time; releasing
the dead-man or losing the controller sends neutral immediately.
"""
from time import monotonic

from PySide6.QtCore import QObject, QTimer

from ..gamepad import DISCONNECTED, Mapping, open_backend
from ..status_limits import STATUS_TIMEOUT_S


class GamepadPoller(QObject):
    def __init__(self, link, mapping=None, backend=None, hz=100, parent=None):
        super().__init__(parent)
        self.link = link
        self.mapping = mapping or Mapping()
        self.backend = backend if backend is not None else open_backend()
        self.state = DISCONNECTED
        self.error = None
        self._previous = frozenset()
        self.window_active = lambda: False
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(max(1, round(1000 / hz)))

    @property
    def status(self):
        return self.error or getattr(self.backend, "status", "")

    def poll(self):
        try:
            pad = self.backend.read()
            self.error = None
        except Exception as exc:          # never let input errors stop the GUI
            pad, self.error = DISCONNECTED, f"Gamepad error: {exc}"
        pressed = pad.buttons - self._previous
        self._previous = pad.buttons
        self.state = pad
        m, link = self.mapping, self.link
        with link.lock:
            k = link.keyboard
            if m.stop in pressed:
                k.emergency()
                link.publish()
                return
            was_driving = k.pad is not None
            active = bool(self.window_active())
            throttle, steering = m.axes(pad) if pad.connected else (0., 0.)
            deadman = pad.connected and active and m.deadman in pad.buttons
            if was_driving and not pad.connected:
                link.disable()
                return
            k.pad_input(deadman, throttle, steering)
            if was_driving and k.pad is None:
                link.publish()            # immediate neutral, as on Space release
            if not active or deadman:
                return
            if m.enable in pressed:
                if k.enabled:
                    link.disable()
                elif link.ready() and not (k.keys or k.stop or k.reset):
                    k.enabled = True
            elif m.reset in pressed and (throttle, steering) == (0., 0.):
                f = link.feedback
                if f and f.emergency_stop and monotonic() - link.received < STATUS_TIMEOUT_S:
                    k.request_reset()
                    link.publish()

    def stop(self):
        self.timer.stop()
        self.backend.close()
