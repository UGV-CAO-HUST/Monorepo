"""Single operator lease, input validation and monotonic command deadline."""
import math

COMMAND_STAMP_TOLERANCE_NS = 800_000_000


class Controller:
    def __init__(self, forward_limit, reverse_limit, steering_limit, throttle_slew,
                 steering_slew, watchdog_ms, forward_hz):
        limits = forward_limit, reverse_limit, steering_limit
        if not all(math.isfinite(v) and 0 <= v <= 1 for v in limits):
            raise ValueError("Normalized limits must be within [0, 1]")
        if not all(math.isfinite(v) and v > 0 for v in
                   (throttle_slew, steering_slew, watchdog_ms, forward_hz)):
            raise ValueError("Rates and timeouts must be positive and finite")
        self.limits = limits
        self.slew = throttle_slew, steering_slew
        self.period = 1 / forward_hz
        self.timeout = watchdog_ms / 1000
        self.stopped = False
        self.reset = False
        self.stamp = -1
        self.clear()

    def clear(self):
        self.owner = None
        self.last = float("-inf")
        self.target = self.applied = (0., 0.)
        self.updated = None
        self.reset = False

    def receive(self, msg, source, stamp, wall_ns, now):
        if msg.emergency_stop:
            self.stopped = True
            self.stamp = max(self.stamp, min(stamp, wall_ns))
            self.clear()
            return
        if now - self.last >= self.timeout:
            self.clear()
        if self.owner is not None and source != self.owner:
            return
        if not msg.enabled and not msg.reset_stop and self.owner is None:
            return
        axes = msg.throttle, msg.steering
        if (not all(math.isfinite(v) and abs(v) <= 1 for v in axes)
                or abs(wall_ns - stamp) > COMMAND_STAMP_TOLERANCE_NS or stamp <= self.stamp):
            self.clear()
            return
        if not msg.enabled:
            self.clear()
            self.stamp = stamp
            if msg.reset_stop and axes == (0., 0.):
                self.stopped = False
                self.reset = True
                self.last = now
            return
        if self.stopped or msg.reset_stop or (self.owner is None and axes != (0., 0.)):
            return
        self.owner = source
        self.last = now
        self.stamp = stamp
        self.reset = False
        forward, reverse, steering = self.limits
        self.target = (min(forward, max(-reverse, axes[0])),
                       min(steering, max(-steering, axes[1])))

    def output(self, now):
        if now - self.last >= self.timeout:
            self.clear()
        enabled = self.owner is not None and not self.stopped
        if enabled:
            dt = min(self.period, max(0., now - self.updated)) if self.updated is not None else 0.
            self.applied = tuple(old + max(-rate * dt, min(rate * dt, target - old))
                                 for old, target, rate in zip(self.applied, self.target, self.slew))
        self.updated = now
        return (*self.applied, enabled, self.stopped, self.reset)
