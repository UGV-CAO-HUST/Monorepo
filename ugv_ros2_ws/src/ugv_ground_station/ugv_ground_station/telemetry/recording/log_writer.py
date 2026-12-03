import csv
from datetime import datetime, timezone
from math import sqrt

from ..imu_buffer import STALE_S


HEADER = ("sample_index", "elapsed_time_s", "ros_timestamp_ns", "receive_timestamp_ns",
          "ax_m_s2", "ay_m_s2", "az_m_s2", "gx_rad_s", "gy_rad_s", "gz_rad_s")
GAP_NS = round(STALE_S * 1e9)


def local_time(epoch_ns):
    sec, ns = divmod(epoch_ns, 10**9)
    return datetime.fromtimestamp(sec, timezone.utc).replace(microsecond=ns // 1000).astimezone()


def session_directory(root, start):
    root.mkdir(parents=True, exist_ok=True)
    name = start.strftime("%Y-%m-%d_%H-%M-%S")
    suffix = 0
    while True:
        path = root / (f"{name}_{suffix:02d}" if suffix else name)
        try:
            path.mkdir()
            return path
        except FileExistsError:
            suffix += 1


class LogWriter:
    """All state here belongs to the disk worker. Interval moments use Welford's method."""

    def __init__(self):
        self.rows = 0
        self.flushed = 0
        self.previous_ns = None
        self.frame = None
        self.mean = self.m2 = 0.0
        self.minimum = float("inf")
        self.maximum = 0
        self.gaps = 0

    def gap(self, meta, start_ns, end_ns):
        if end_ns - start_ns >= GAP_NS:
            self.gaps += 1
            meta.write(f"Reception silence (s): {start_ns / 1e9:.9f} to {end_ns / 1e9:.9f}\n")

    def record(self, path, meta, batches):
        with (path / "imu_data.csv").open("x", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(HEADER)
            stream.flush()
            for batch in batches:
                for elapsed, received, stamp, frame, accel, gyro in batch:
                    writer.writerow((self.rows + 1, f"{elapsed // 10**9}.{elapsed % 10**9:09d}",
                                     stamp, received, *accel, *gyro))
                    if frame != self.frame:
                        meta.write(f"Coordinate frame at sample {self.rows + 1}: {frame!r}\n")
                        self.frame = frame
                    self.gap(meta, self.previous_ns or 0, elapsed)
                    if self.previous_ns is not None:
                        dt = elapsed - self.previous_ns
                        self.minimum = min(self.minimum, dt)
                        self.maximum = max(self.maximum, dt)
                        delta = dt - self.mean
                        self.mean += delta / self.rows
                        self.m2 += delta * (dt - self.mean)
                    self.previous_ns = elapsed
                    self.rows += 1
                stream.flush()
                self.flushed = self.rows
                meta.flush()

    def summary(self, meta, end_wall, duration_ns, count, errors):
        self.gap(meta, self.previous_ns or 0, duration_ns)
        if self.frame is None:
            meta.write("Coordinate frame: unavailable\n")
        intervals = self.rows - 1
        def metric(value):
            return "unavailable" if value is None else f"{value:.12g}"
        for label, value in (
                ("End", local_time(end_wall).isoformat()),
                ("Duration (s)", f"{duration_ns / 1e9:.9f}"),
                ("Received samples", count), ("CSV rows confirmed flushed", self.flushed),
                ("Average reception frequency (Hz)", metric(1e9 / self.mean if self.mean else None)),
                ("Minimum inter-arrival (s)", metric(self.minimum / 1e9 if intervals > 0 else None)),
                ("Maximum inter-arrival (s)", metric(self.maximum / 1e9 if intervals > 0 else None)),
                ("Inter-arrival population SD (s)",
                 metric(sqrt(max(0, self.m2) / intervals) / 1e9 if intervals > 0 else None)),
                ("Reception silences", self.gaps)):
            meta.write(f"{label}: {value}\n")
        for error in errors:
            meta.write(f"Recording error: {error}\n")
