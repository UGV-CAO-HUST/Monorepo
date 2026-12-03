from collections import deque
from dataclasses import dataclass
from itertools import pairwise
from statistics import pstdev
from threading import Lock
import time


@dataclass(frozen=True, slots=True)
class Measurement:
    received: float                     # Monotonic seconds on the desktop
    stamp_ns: int                       # Acquisition time from the ROS header
    frame: str
    acceleration: tuple[float, float, float]
    angular_velocity: tuple[float, float, float]
    transit_s: float | None = None      # Only supplied with synchronized clocks


STALE_S = 0.5
DISCONNECTED_S = 2.0
MAX_WINDOW_S = 60


@dataclass(frozen=True, slots=True)
class Snapshot:
    history: tuple[Measurement, ...]
    latest: Measurement | None
    status: str
    count: int
    last_rx_s: float | None
    hz: float | None
    jitter_s: float | None
    age_s: float | None


class ImuBuffer:
    def __init__(self, capacity=12000):
        if capacity < 2:
            raise ValueError("capacity must be at least two")
        self._history = deque(maxlen=capacity)
        self._arrivals = deque(maxlen=256)
        self._latest = None
        self._count = 0
        self._lock = Lock()

    def append(self, sample):
        with self._lock:
            if self._latest is not None:
                if self._latest.frame != sample.frame:
                    self._history.clear()
                    self._arrivals.clear()
                elif sample.received - self._latest.received >= STALE_S:
                    self._arrivals.clear()
            self._history.append(sample)
            self._arrivals.append(sample.received)
            self._latest = sample
            self._count += 1

    def clear_history(self):
        with self._lock:
            self._history.clear()

    def snapshot(self, window=10, now=None):
        with self._lock:
            if now is None:
                now = time.monotonic()
            cutoff = now - min(MAX_WINDOW_S, max(0, window))
            # Walk back only through the requested interval.
            history = []
            for sample in reversed(self._history):
                if sample.received < cutoff:
                    break
                history.append(sample)
            latest, count = self._latest, self._count
            arrivals = tuple(t for t in self._arrivals if now - t <= 2.0)
        history.reverse()
        if latest is None:
            return Snapshot((), None, "Waiting for data", count, None, None, None, None)
        since = max(0.0, now - latest.received)
        status = "Receiving data"
        if since >= DISCONNECTED_S:
            status = "Disconnected"
        elif since >= STALE_S:
            status = "Stale data"
        intervals = [b - a for a, b in pairwise(arrivals)]
        hz = jitter = None
        if status == "Receiving data" and intervals and sum(intervals) > 0:
            hz = len(intervals) / sum(intervals)
            if len(intervals) > 1:
                jitter = pstdev(intervals)
        age = None if latest.transit_s is None else since + latest.transit_s
        return Snapshot(tuple(history), latest, status, count, since, hz, jitter, age)
