from collections import deque
from dataclasses import dataclass
import logging
import os
from pathlib import Path
import subprocess
import sys
from threading import Condition, Thread
import time

from .log_writer import LogWriter, local_time, session_directory


def export_graphs(directory, duration_ns, start):
    # Terminal Ctrl+C should finalize the application even if export is already running.
    subprocess.run([sys.executable, "-m", __package__ + ".graph_exporter",
                    str(directory), str(duration_ns), start], check=True,
                   start_new_session=os.name == "posix",
                   creationflags=subprocess.CREATE_NEW_PROCESS_GROUP if os.name == "nt" else 0,
                   stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)


@dataclass(frozen=True)
class Status:
    phase: str
    elapsed: float
    count: int
    directory: Path | None
    error: str


class Recorder:
    def __init__(self, root, *, capacity=8192, exporter=export_graphs,
                 monotonic_ns=time.monotonic_ns, wall_ns=time.time_ns):
        if capacity < 1:
            raise ValueError("Recording queue capacity must be positive")
        self.root = Path(root).expanduser().absolute()
        self.topic = "/imu/data_raw"
        self.capacity = capacity
        self._export = exporter
        self._clock, self._wall = monotonic_ns, wall_ns
        self._condition = Condition()
        self._pending = deque()
        self._thread = None
        self._phase = "Ready"
        self._start = self._end = self._count = 0
        self._directory = None
        self._errors = []

    def start(self):
        with self._condition:
            if self._phase in ("Recording", "Saving"):
                return False
            self._start, self._start_wall = self._clock(), self._wall()
            self._end = self._start
            self._count = 0
            self._directory = None
            self._errors = []
            self._phase = "Recording"
            self._thread = Thread(target=self._write, name="imu-log-writer")
            self._thread.start()
            return True

    def receive(self, stamp, frame, acceleration, angular_velocity):
        """Linearize start, reception and stop on the same monotonic clock."""
        with self._condition:
            now = self._clock()
            if self._phase == "Recording":
                self._count += 1
                if len(self._pending) == self.capacity:
                    self._errors.append(f"Writer queue full at sample {self._count}; recording stopped.")
                    self._stop_locked(now)
                else:
                    self._pending.append((now - self._start, self._wall(), stamp, frame,
                                          acceleration, angular_velocity))
                    self._condition.notify()
            return now / 1e9

    def _stop_locked(self, now):
        self._end, self._end_wall = now, self._wall()
        self._phase = "Saving"
        self._condition.notify_all()

    def stop(self):
        with self._condition:
            if self._phase == "Recording":
                self._stop_locked(self._clock())

    def close(self):
        """Call after the event loop exits. Finish both disk writes and graph export."""
        self.stop()
        if self._thread is not None:
            self._thread.join()

    def status(self):
        with self._condition:
            end = self._clock() if self._phase == "Recording" else self._end
            return Status(self._phase, (end - self._start) / 1e9, self._count,
                          self._directory, "\n".join(self._errors))

    def _batches(self):
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._pending or self._phase != "Recording")
                if not self._pending:
                    return
                batch = [self._pending.popleft() for _ in range(min(256, len(self._pending)))]
            yield batch

    def _fail(self, error):
        with self._condition:
            if self._phase == "Recording":
                self._stop_locked(self._clock())
            self._errors.append(error)
        logging.error("%s", error)

    def _write(self):
        log = LogWriter()
        try:
            start = local_time(self._start_wall)
            directory = session_directory(self.root, start)
            with self._condition:
                self._directory = directory
            with (directory / "metadata.txt").open("x", encoding="utf-8") as meta:
                meta.write(f"Start: {start.isoformat()} ({start.tzname()})\nTopic: {self.topic}\n"
                           "Message type: sensor_msgs/msg/Imu\n"
                           "Units: acceleration m/s², angular velocity rad/s\n")
                meta.flush()
                try:
                    log.record(directory, meta, self._batches())
                except Exception as exc:
                    self._fail(f"Data writing failed: {exc}")
                duration = self._end - self._start
                if log.flushed != self._count:
                    self._fail(f"{log.flushed} CSV rows confirmed flushed for {self._count} received.")
                log.summary(meta, self._end_wall, duration, self._count, self._errors)
            if log.flushed == self._count and not self._errors:
                try:
                    self._export(directory, duration, start.isoformat())
                except Exception as exc:
                    detail = (getattr(exc, "stderr", "") or str(exc)).strip() or type(exc).__name__
                    self._fail(f"Graph export failed: {detail.splitlines()[-1]}")
                    with (directory / "metadata.txt").open("a", encoding="utf-8") as meta:
                        meta.write(self._errors[-1] + "\n")
        except Exception as exc:
            self._fail(f"Session output failed in {self._directory or self.root}: {exc}. "
                       f"{log.flushed} CSV rows confirmed flushed.")
        finally:
            with self._condition:
                if self._phase == "Recording":
                    self._stop_locked(self._clock())
                self._pending.clear()
                self._phase = "Incomplete" if self._errors else "Saved"
