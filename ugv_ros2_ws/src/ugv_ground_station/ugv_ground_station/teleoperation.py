"""Operator intent. All access is serialized by the station's command lock."""
class Keyboard:
    def __init__(self):
        self.keys = set()
        self.enabled = self.stop = self.reset = False
        self.throttle_limit = .2
        self.steering_limit = .5
        # Gamepad: (throttle, steering) in [-1, 1] while its dead-man is held, else None.
        self.pad = None
        self.pad_centered = False

    @property
    def deadman(self):
        return "Space" in self.keys or self.pad is not None

    def disable(self):
        self.enabled = False
        self.keys.clear()
        self.pad = None
        self.pad_centered = False

    def emergency(self):
        self.disable()
        self.stop, self.reset = True, False

    def request_reset(self):
        self.disable()
        self.stop, self.reset = False, True

    def key(self, key, down):
        if self.enabled and down:
            self.keys.add(key)
        elif not down:
            self.keys.discard(key)
            if key == "Space":
                self.keys.clear()

    def pad_input(self, deadman, throttle, steering):
        """Analog demand from a gamepad. Like the keyboard, motion needs the dead-man held,
        and after it is pressed the axes must pass through neutral before they take effect,
        so a held trigger or deflected stick never produces a jump in demand."""
        if not (self.enabled and deadman):
            self.pad = None
            self.pad_centered = False
            return
        if not self.pad_centered and throttle == 0. and steering == 0.:
            self.pad_centered = True
        clamp = lambda v: max(-1., min(1., v))
        self.pad = (clamp(throttle), clamp(steering)) if self.pad_centered else (0., 0.)

    def command(self, armed):
        keys_active = self.enabled and "Space" in self.keys and not self.stop
        pad_active = self.enabled and self.pad is not None and not self.stop
        active = keys_active or pad_active
        if pad_active and (self.pad != (0., 0.) or not keys_active):
            t, s = self.pad
        else:
            t = ("W" in self.keys) - ("S" in self.keys)
            s = ("A" in self.keys) - ("D" in self.keys)
        return (t * self.throttle_limit if active and armed else 0.,
                s * self.steering_limit if active and armed else 0.,
                active, self.stop, self.reset)
