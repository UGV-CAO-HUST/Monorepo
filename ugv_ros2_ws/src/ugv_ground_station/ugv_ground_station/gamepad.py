"""Game controller input without third-party packages.

Windows: XInput (xinput1_4.dll / xinput1_3.dll / xinput9_1_0.dll) through ctypes, i.e. Xbox
controllers and anything presenting itself as one.
Linux:   the kernel evdev gamepad interface (/dev/input/event*), which exposes Xbox (xpad,
xone, xpadneo, Bluetooth), PlayStation and most other pads with the same standard codes.

Every backend returns a normalised ``PadState``: sticks in [-1, 1] with up/right positive,
triggers in [0, 1], and button names in XInput terms (A B X Y LB RB BACK START LS RS).
"""
from dataclasses import dataclass, field
import math
import os
import struct
import sys
import time

STICK_DEADZONE = 7849 / 32767     # XINPUT_GAMEPAD_LEFT_THUMB_DEADZONE
TRIGGER_DEADZONE = 30 / 255       # XINPUT_GAMEPAD_TRIGGER_THRESHOLD
RESCAN_S = 1.0


@dataclass(frozen=True)
class PadState:
    connected: bool = False
    name: str = ""
    lx: float = 0.
    ly: float = 0.
    rx: float = 0.
    ry: float = 0.
    lt: float = 0.
    rt: float = 0.
    buttons: frozenset = field(default_factory=frozenset)


DISCONNECTED = PadState()


def deadzone(value, zone):
    """Scaled dead zone: 0 inside, then linear from 0 to ±1 so small motions remain usable."""
    if not math.isfinite(value):
        return 0.
    magnitude = abs(value)
    if magnitude <= zone:
        return 0.
    return math.copysign(min(1., (magnitude - zone) / (1. - zone)), value)


# --------------------------------------------------------------------------- Windows / XInput
class XInputBackend:
    BUTTONS = {0x0010: "START", 0x0020: "BACK", 0x0040: "LS", 0x0080: "RS", 0x0100: "LB",
               0x0200: "RB", 0x1000: "A", 0x2000: "B", 0x4000: "X", 0x8000: "Y",
               0x0001: "UP", 0x0002: "DOWN", 0x0004: "LEFT", 0x0008: "RIGHT"}

    def __init__(self, dll=None):
        import ctypes
        from ctypes import wintypes

        class Gamepad(ctypes.Structure):
            _fields_ = [("wButtons", wintypes.WORD), ("bLeftTrigger", ctypes.c_ubyte),
                        ("bRightTrigger", ctypes.c_ubyte), ("sThumbLX", ctypes.c_short),
                        ("sThumbLY", ctypes.c_short), ("sThumbRX", ctypes.c_short),
                        ("sThumbRY", ctypes.c_short)]

        class State(ctypes.Structure):
            _fields_ = [("dwPacketNumber", wintypes.DWORD), ("Gamepad", Gamepad)]

        self._ctypes, self._State = ctypes, State
        if dll is None:
            for name in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
                try:
                    dll = ctypes.WinDLL(name)
                    break
                except OSError:
                    continue
            else:
                raise OSError("XInput DLL not found")
        self._get = dll.XInputGetState
        self._get.argtypes = [wintypes.DWORD, ctypes.POINTER(State)]
        self._get.restype = wintypes.DWORD
        self.index = None
        self._next_scan = 0.
        self.status = "No XInput controller"

    def _query(self, index):
        state = self._State()
        return state if self._get(index, self._ctypes.byref(state)) == 0 else None

    def read(self):
        state = self._query(self.index) if self.index is not None else None
        if state is None:
            self.index = None
            now = time.monotonic()
            if now < self._next_scan:       # polling empty slots is slow on some systems
                return DISCONNECTED
            self._next_scan = now + RESCAN_S
            for index in range(4):
                state = self._query(index)
                if state is not None:
                    self.index = index
                    break
            else:
                self.status = "No XInput controller"
                return DISCONNECTED
        g = state.Gamepad
        self.status = f"XInput controller {self.index + 1}"
        return PadState(True, self.status,
                        max(-1., g.sThumbLX / 32767), max(-1., g.sThumbLY / 32767),
                        max(-1., g.sThumbRX / 32767), max(-1., g.sThumbRY / 32767),
                        g.bLeftTrigger / 255, g.bRightTrigger / 255,
                        frozenset(n for bit, n in self.BUTTONS.items() if g.wButtons & bit))

    def close(self):
        self.index = None


# --------------------------------------------------------------------------- Linux / evdev
EV_SYN, EV_KEY, EV_ABS = 0x00, 0x01, 0x03
SYN_DROPPED = 3
ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ, ABS_GAS, ABS_BRAKE = 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x09, 0x0a
BTN_GAMEPAD = 0x130
EVDEV_BUTTONS = {0x130: "A", 0x131: "B", 0x133: "X", 0x134: "Y", 0x136: "LB", 0x137: "RB",
                 0x13a: "BACK", 0x13b: "START", 0x13d: "LS", 0x13e: "RS"}
_EVENT = struct.Struct("llHHi")      # struct input_event on 64-bit Linux
_ABSINFO = struct.Struct("6i")


def _ioc_read(nr, size):
    return (2 << 30) | (size << 16) | (ord("E") << 8) | nr


def _bit(bitmap, n):
    return bool(bitmap[n // 8] >> (n % 8) & 1) if n // 8 < len(bitmap) else False


def sysfs_has_bit(text, n):
    """Decode a sysfs capability bitmap ("1 0 ffff..." words, most significant first)."""
    words = text.split()[::-1]
    bits = 64 if sys.maxsize > 2**32 else 32
    i = n // bits
    return i < len(words) and bool(int(words[i], 16) >> (n % bits) & 1)


class EvdevBackend:
    def __init__(self, root="/dev/input", sysfs="/sys/class/input"):
        self.root, self.sysfs = root, sysfs
        self.fd = None
        self.path = None
        self._next_scan = 0.
        self.status = "No gamepad"
        self._reset_state()

    def _reset_state(self):
        self.name = ""
        self.axes = {}
        self.ranges = {}
        self.keys = set()
        self.layout = {}

    def candidates(self):
        try:
            names = sorted(n for n in os.listdir(self.sysfs) if n.startswith("event"))
        except OSError:
            return []
        found = []
        for name in names:
            try:
                with open(os.path.join(self.sysfs, name, "device", "capabilities", "key")) as f:
                    if sysfs_has_bit(f.read(), BTN_GAMEPAD):
                        found.append(os.path.join(self.root, name))
            except OSError:
                continue
        return found

    def _open(self):
        import fcntl
        denied = []
        for path in self.candidates():
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | getattr(os, "O_CLOEXEC", 0))
            except PermissionError:
                denied.append(path)
                continue
            except OSError:
                continue
            try:
                name = bytearray(256)
                fcntl.ioctl(fd, _ioc_read(0x06, len(name)), name)
                bits = bytearray(8)
                fcntl.ioctl(fd, _ioc_read(0x20 + EV_ABS, len(bits)), bits)
            except OSError:
                os.close(fd)
                continue
            self._reset_state()
            self.fd, self.path = fd, path
            self.name = name.split(b"\0", 1)[0].decode(errors="replace") or os.path.basename(path)
            for code in (ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ, ABS_GAS, ABS_BRAKE):
                if _bit(bits, code):
                    info = bytearray(_ABSINFO.size)
                    fcntl.ioctl(fd, _ioc_read(0x40 + code, len(info)), info)
                    value, lo, hi = _ABSINFO.unpack(info)[:3]
                    self.ranges[code], self.axes[code] = (lo, hi), value
            # Xbox pads over Bluetooth (hid-microsoft) report triggers as GAS/BRAKE and the
            # right stick on Z/RZ; xpad, xone and PlayStation drivers use Z/RZ for triggers.
            if ABS_GAS in self.ranges and ABS_BRAKE in self.ranges:
                self.layout = {"lt": ABS_BRAKE, "rt": ABS_GAS, "rx": ABS_Z, "ry": ABS_RZ}
            else:
                self.layout = {"lt": ABS_Z, "rt": ABS_RZ, "rx": ABS_RX, "ry": ABS_RY}
            self._sync_keys()
            self.status = self.name
            return True
        self.status = ("Gamepad found but access denied (add user to the 'input' group)"
                       if denied else "No gamepad")
        return False

    def _sync_keys(self):
        import fcntl
        keys = bytearray(96)
        try:
            fcntl.ioctl(self.fd, _ioc_read(0x18, len(keys)), keys)     # EVIOCGKEY
        except OSError:
            return
        self.keys = {code for code in EVDEV_BUTTONS if _bit(keys, code)}

    def _resync(self):
        import fcntl
        for code in self.ranges:
            info = bytearray(_ABSINFO.size)
            try:
                fcntl.ioctl(self.fd, _ioc_read(0x40 + code, len(info)), info)
                self.axes[code] = _ABSINFO.unpack(info)[0]
            except OSError:
                pass
        self._sync_keys()

    def _drop(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
        self.fd = self.path = None
        self._reset_state()
        self.status = "Gamepad disconnected"

    def _axis(self, code, centred=True):
        if code not in self.ranges:
            return 0.
        lo, hi = self.ranges[code]
        if hi <= lo:
            return 0.
        value = self.axes.get(code, lo)
        if centred:
            return max(-1., min(1., (2 * value - lo - hi) / (hi - lo)))
        return max(0., min(1., (value - lo) / (hi - lo)))

    def feed(self, data):
        """Apply raw input_event bytes (separated out for testing)."""
        for offset in range(0, len(data) - _EVENT.size + 1, _EVENT.size):
            _, _, kind, code, value = _EVENT.unpack_from(data, offset)
            if kind == EV_ABS:
                self.axes[code] = value
            elif kind == EV_KEY and code in EVDEV_BUTTONS:
                (self.keys.add if value else self.keys.discard)(code)
            elif kind == EV_SYN and code == SYN_DROPPED and self.fd is not None:
                self._resync()

    def state(self):
        lay = self.layout
        return PadState(True, self.name, self._axis(ABS_X), -self._axis(ABS_Y),
                        self._axis(lay.get("rx", ABS_RX)), -self._axis(lay.get("ry", ABS_RY)),
                        self._axis(lay.get("lt", ABS_Z), False), self._axis(lay.get("rt", ABS_RZ), False),
                        frozenset(EVDEV_BUTTONS[c] for c in self.keys))

    def read(self):
        if self.fd is None:
            now = time.monotonic()
            if now < self._next_scan:
                return DISCONNECTED
            self._next_scan = now + RESCAN_S
            if not self._open():
                return DISCONNECTED
        while True:
            try:
                data = os.read(self.fd, _EVENT.size * 64)
            except BlockingIOError:
                break
            except OSError:                       # ENODEV: unplugged
                self._drop()
                self._next_scan = time.monotonic() + RESCAN_S
                return DISCONNECTED
            if not data:
                break
            self.feed(data)
        return self.state()

    def close(self):
        self._drop()


class NullBackend:
    status = "Gamepad not supported on this platform"

    def read(self):
        return DISCONNECTED

    def close(self):
        pass


def open_backend():
    try:
        if sys.platform == "win32":
            return XInputBackend()
        if sys.platform.startswith("linux"):
            return EvdevBackend()
    except OSError as exc:
        backend = NullBackend()
        backend.status = f"Gamepad unavailable: {exc}"
        return backend
    return NullBackend()


# --------------------------------------------------------------------------- mapping
@dataclass
class Mapping:
    """``throttle``: "triggers" (RT forward, LT reverse) or "stick" (left stick Y)."""
    throttle: str = "triggers"
    deadman: str = "RB"
    stop: str = "B"
    reset: str = "BACK"
    enable: str = "START"
    stick_deadzone: float = STICK_DEADZONE
    trigger_deadzone: float = TRIGGER_DEADZONE

    def axes(self, pad):
        """Normalised (throttle, steering); steering positive is left, matching TeleopCommand."""
        if self.throttle == "stick":
            throttle = deadzone(pad.ly, self.stick_deadzone)
        else:
            throttle = (deadzone(pad.rt, self.trigger_deadzone)
                        - deadzone(pad.lt, self.trigger_deadzone))
        steering = -deadzone(pad.lx, self.stick_deadzone)
        return throttle, steering

    def help(self):
        throttle = "RT forward / LT reverse" if self.throttle != "stick" else "left stick ↕ throttle"
        return (f"Hold {self.deadman} (dead-man) · {throttle} · left stick ↔ steering · "
                f"{self.stop} stop · {self.reset} reset · {self.enable} enable/disable")
