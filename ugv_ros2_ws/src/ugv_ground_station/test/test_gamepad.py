import os
import struct
import unittest
from threading import RLock
from time import monotonic
from types import SimpleNamespace

from ugv_ground_station.gamepad import (EV_ABS, EV_KEY, EvdevBackend, Mapping, PadState, XInputBackend,
                                        deadzone, sysfs_has_bit)
from ugv_ground_station.teleoperation import Keyboard


class KeyboardPadTest(unittest.TestCase):
    def test_requires_enable_deadman_and_neutral_first(self):
        k = Keyboard()
        k.pad_input(True, .8, 0.)
        self.assertIsNone(k.pad)                      # not enabled
        k.enabled = True
        k.pad_input(True, .8, .3)                     # trigger already pulled: stays neutral
        self.assertEqual(k.command(True)[:3], (0., 0., True))
        k.pad_input(True, 0., 0.)
        k.pad_input(True, .5, -1.)
        self.assertEqual(k.command(True)[:3], (.5 * .2, -.5, True))
        self.assertEqual(k.command(False)[:2], (0., 0.))   # not armed => no motion
        k.pad_input(False, .5, -1.)                   # dead-man released
        self.assertEqual(k.command(True)[:3], (0., 0., False))
        k.pad_input(True, .5, 0.)                     # must re-centre after re-press
        self.assertEqual(k.command(True)[:2], (0., 0.))

    def test_stop_overrides_and_disable_clears(self):
        k = Keyboard()
        k.enabled = True
        k.pad_input(True, 0., 0.)
        k.pad_input(True, 1., 0.)
        self.assertTrue(k.deadman)
        k.emergency()
        self.assertIsNone(k.pad)
        self.assertEqual(k.command(True), (0., 0., False, True, False))


class MappingTest(unittest.TestCase):
    def test_deadzone_and_axes(self):
        self.assertEqual(deadzone(.1, .24), 0.)
        self.assertAlmostEqual(deadzone(-1., .24), -1.)
        self.assertEqual(deadzone(float("nan"), .1), 0.)
        m = Mapping()
        self.assertEqual(m.axes(PadState(True, lt=.05, rt=.1, lx=.2)), (0., -0.))
        t, s = m.axes(PadState(True, rt=1., lt=0., lx=-1.))
        self.assertEqual((t, s), (1., 1.))            # stick left => steering left (+)
        t, _ = Mapping(throttle="stick").axes(PadState(True, ly=-1., rt=1.))
        self.assertEqual(t, -1.)


class FakeXInput:
    """Stands in for xinput1_4.dll: XInputGetState(index, byref(state))."""
    def __init__(self, slots):
        self.slots = slots
        outer = self

        class Function:
            def __call__(self, index, pointer):
                if index not in outer.slots:
                    return 1167                        # ERROR_DEVICE_NOT_CONNECTED
                g = pointer._obj.Gamepad
                (g.wButtons, g.bLeftTrigger, g.bRightTrigger, g.sThumbLX,
                 g.sThumbLY, g.sThumbRX, g.sThumbRY) = outer.slots[index]
                return 0
        self.XInputGetState = Function()


class XInputTest(unittest.TestCase):
    def test_parse_state(self):
        try:
            from ctypes import wintypes  # noqa: F401
        except (ImportError, ValueError):
            self.skipTest("ctypes.wintypes unavailable")
        dll = FakeXInput({2: (0x0200 | 0x2000, 255, 0, -32768, 32767, 0, 0)})
        backend = XInputBackend(dll)
        pad = backend.read()
        self.assertTrue(pad.connected)
        self.assertEqual(backend.index, 2)
        self.assertEqual(pad.buttons, frozenset({"RB", "B"}))
        self.assertEqual((pad.lx, pad.ly, pad.lt, pad.rt), (-1., 1., 1., 0.))
        del dll.slots[2]
        self.assertFalse(backend.read().connected)


EVENT = struct.Struct("llHHi")


class EvdevTest(unittest.TestCase):
    def test_sysfs_bitmap(self):
        # BTN_GAMEPAD (0x130 = 304) lies in the 5th 64-bit word from the right
        self.assertTrue(sysfs_has_bit("7fdb000000000000 0 0 0 0", 0x130))
        self.assertFalse(sysfs_has_bit("0 0 0 0 0", 0x130))

    def test_events_and_layouts(self):
        b = EvdevBackend("/nonexistent", "/nonexistent")
        b.name = "Xbox Wireless Controller"
        b.ranges = {0: (-32768, 32767), 1: (-32768, 32767), 2: (0, 1023), 5: (0, 1023)}
        b.layout = {"lt": 2, "rt": 5, "rx": 3, "ry": 4}
        data = b"".join(EVENT.pack(0, 0, *e) for e in (
            (EV_ABS, 0, -32768), (EV_ABS, 1, -32768), (EV_ABS, 5, 1023),
            (EV_KEY, 0x137, 1), (EV_KEY, 0x131, 1), (EV_KEY, 0x131, 0)))
        b.feed(data)
        pad = b.state()
        self.assertEqual((pad.lx, pad.ly, pad.rt, pad.lt), (-1., 1., 1., 0.))
        self.assertEqual(pad.buttons, frozenset({"RB"}))

    def test_no_devices(self):
        b = EvdevBackend("/nonexistent", "/nonexistent")
        self.assertFalse(b.read().connected)


class FakeBackend:
    status = "fake"

    def __init__(self):
        self.pad = PadState(True, "Fake pad")

    def read(self):
        return self.pad

    def close(self):
        pass


class FakeLink:
    def __init__(self):
        self.lock = RLock()
        self.keyboard = Keyboard()
        self.feedback = SimpleNamespace(calibrated=True, watchdog=False, emergency_stop=False, armed=True)
        self.received = monotonic()
        self.published = []

    def ready(self):
        return True

    def publish(self):
        self.published.append(self.keyboard.command(self.feedback.armed))

    def disable(self):
        self.keyboard.disable()
        self.publish()


class PollerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from PySide6.QtWidgets import QApplication
        cls.app = QApplication.instance() or QApplication([])

    def test_enable_drive_release_stop_and_unplug(self):
        from ugv_ground_station.ui.gamepad_poller import GamepadPoller
        link, backend = FakeLink(), FakeBackend()
        poller = GamepadPoller(link, backend=backend)
        poller.timer.stop()
        active = [False]
        poller.window_active = lambda: active[0]
        press = lambda *b, **axes: setattr(backend, "pad", PadState(True, "Fake pad", buttons=frozenset(b), **axes))

        press("START"); poller.poll()
        self.assertFalse(link.keyboard.enabled)          # window not active
        press(); poller.poll()
        active[0] = True
        press("START"); poller.poll()
        self.assertTrue(link.keyboard.enabled)
        press("RB", rt=1.); poller.poll()
        self.assertEqual(link.keyboard.command(True)[0], 0.)   # trigger held at dead-man press
        press("RB"); poller.poll()
        press("RB", rt=1., lx=-1.); poller.poll()
        self.assertEqual(link.keyboard.command(True)[:3], (.2, .5, True))
        press(rt=1.); poller.poll()                        # dead-man released => neutral sent
        self.assertEqual(link.published[-1][:3], (0., 0., False))
        press("RB"); poller.poll()
        press("RB", "B"); poller.poll()                    # stop always wins
        self.assertTrue(link.keyboard.stop)
        self.assertTrue(link.published[-1][3])
        link.keyboard.stop = False
        link.keyboard.enabled = True
        press("RB"); poller.poll()
        backend.pad = PadState(); poller.poll()            # unplugged while driving
        self.assertFalse(link.keyboard.enabled)
        self.assertEqual(link.published[-1][:3], (0., 0., False))

    def test_reset_requires_latched_stop_and_released_controls(self):
        from ugv_ground_station.ui.gamepad_poller import GamepadPoller
        link, backend = FakeLink(), FakeBackend()
        poller = GamepadPoller(link, backend=backend)
        poller.timer.stop()
        poller.window_active = lambda: True
        link.feedback.emergency_stop = True
        backend.pad = PadState(True, buttons=frozenset({"BACK"}), rt=1.)
        poller.poll()
        self.assertFalse(link.keyboard.reset)              # trigger still pulled
        backend.pad = PadState(True); poller.poll()
        backend.pad = PadState(True, buttons=frozenset({"BACK"})); poller.poll()
        self.assertTrue(link.keyboard.reset)


if __name__ == "__main__":
    unittest.main()
