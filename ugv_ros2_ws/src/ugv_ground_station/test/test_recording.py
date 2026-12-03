import csv
import errno
from pathlib import Path
import statistics
import struct
import time
import tracemalloc
from tempfile import TemporaryDirectory
from threading import Event
import unittest
from unittest.mock import patch

from ugv_ground_station.telemetry.recording import graph_exporter, recorder
from ugv_ground_station.telemetry.recording.log_writer import HEADER, LogWriter
from ugv_ground_station.telemetry.recording.recorder import Recorder


class RecordingTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.now = 10**12
        self.wall = 1795877100123456789
        self.rec = self.manager()

    def manager(self, **kwargs):
        kwargs.setdefault("exporter", lambda *_: None)
        manager = Recorder(self.root, monotonic_ns=lambda: self.now,
                           wall_ns=lambda: self.wall, **kwargs)
        self.addCleanup(manager.close)
        return manager

    def emit(self, stamp=0, frame="imu_link"):
        self.rec.receive(stamp, frame, (1.2345678901234567, -2., 3.), (4., 5., 6.))

    def rows(self):
        with (self.rec.status().directory / "imu_data.csv").open(newline="") as stream:
            return list(csv.reader(stream))

    def metadata(self):
        return (self.rec.status().directory / "metadata.txt").read_text(encoding="utf-8")

    def test_session_boundaries_clocks_collisions_and_statistics(self):
        self.emit()
        self.rec.start()
        self.assertFalse(self.rec.start())
        self.now += 100000001
        self.emit(-8)
        self.now += 250000000
        self.wall -= 10**9
        self.emit(123)
        self.now += 1500000000
        self.emit(123, "imu_test_link")
        self.now += 600000000
        self.rec.stop()
        self.emit()
        self.rec.close()
        state = self.rec.status()
        self.assertEqual((state.phase, state.count), ("Saved", 3))
        self.assertAlmostEqual(state.elapsed, 2.450000001)
        header, first, second, last = self.rows()
        self.assertEqual(header, list(HEADER))
        self.assertEqual(first, ["1", "0.100000001", "-8", str(self.wall + 10**9),
                                 "1.2345678901234567", "-2.0", "3.0", "4.0", "5.0", "6.0"])
        self.assertEqual(second[:4], ["2", "0.350000001", "123", str(self.wall)])
        self.assertEqual(last[0], "3")
        meta = self.metadata()
        for line in ("Received samples: 3", "Minimum inter-arrival (s): 0.25",
                     "Maximum inter-arrival (s): 1.5", "Average reception frequency (Hz): 1.142857",
                     f"Inter-arrival population SD (s): {statistics.pstdev([.25, 1.5])}",
                     "Coordinate frame at sample 3: 'imu_test_link'", "Reception silences: 2"):
            self.assertIn(line, meta)
        self.wall += 10**9
        for count in (0, 1):
            self.rec.start()
            if count:
                self.emit()
            self.rec.close()
            self.assertEqual(self.rec.status().count, count)
            self.assertEqual(len(self.rows()), count + 1)
            self.assertIn("Average reception frequency (Hz): unavailable", self.metadata())
        self.assertEqual(len(list(self.root.iterdir())), 3)
        self.assertEqual(self.rec.status().directory.name, state.directory.name + "_02")

    def test_bounded_queue_stops_visibly_while_disk_stalled(self):
        self.rec = self.manager(capacity=512)
        entered, release = Event(), Event()
        original = recorder.session_directory
        def stalled(*args):
            entered.set()
            if not release.wait(5):
                raise TimeoutError("producer blocked on disk")
            return original(*args)
        with patch.object(recorder, "session_directory", stalled):
            self.rec.start()
            try:
                self.assertTrue(entered.wait(2))
                for i in range(20000):
                    self.emit(i)
                state = self.rec.status()
                self.assertEqual((state.phase, state.count), ("Saving", 513))
                self.assertIn("queue full", state.error)
            finally:
                release.set()
                self.rec.close()
        self.assertEqual(self.rec.status().phase, "Incomplete")
        self.assertEqual(len(self.rows()), 513)
        self.assertIn("512 CSV rows confirmed flushed for 513 received", self.metadata())

    def test_output_and_graph_failures(self):
        self.rec.root = self.root / "file"
        self.rec.root.touch()
        self.rec.start()
        self.rec.close()
        self.assertEqual(self.rec.status().phase, "Incomplete")
        self.assertIn("Session output failed", self.rec.status().error)
        self.rec = self.manager()
        with patch.object(LogWriter, "record", side_effect=OSError(errno.ENOSPC, "disk full")):
            self.rec.start()
            self.rec.close()
        self.assertIn("disk full", self.metadata())
        def fail(*args):
            raise RuntimeError("PDF renderer failed")
        self.rec = self.manager(exporter=fail)
        self.rec.start()
        self.emit()
        self.rec.close()
        self.assertIn("Graph export failed: PDF renderer failed", self.metadata())
        self.assertEqual(len(self.rows()), 2)

    def test_sustained_capture_memory_and_callback_latency(self):
        # Ten minutes of 50 Hz data on the injected clock. At each checkpoint
        # drain to disk so pending I/O does not obscure retained heap growth.
        log = LogWriter()
        with patch.object(recorder, "LogWriter", return_value=log):
            self.rec.start()
            tracemalloc.start()
            try:
                for batch in range(30):
                    latencies = []
                    for i in range(1000):
                        self.now += 20000000
                        before = time.perf_counter_ns()
                        self.emit(1000 * batch + i)
                        latencies.append(time.perf_counter_ns() - before)
                    self.assertLess(sorted(latencies)[989], 20000000)
                    deadline = time.monotonic() + 5
                    while log.flushed < 1000 * (batch + 1):
                        self.assertLess(time.monotonic(), deadline)
                        time.sleep(.005)
                    if batch == 4:
                        baseline = tracemalloc.get_traced_memory()[0]
                self.assertLess(tracemalloc.get_traced_memory()[0] - baseline, 512 * 1024)
            finally:
                tracemalloc.stop()
                self.rec.close()
        self.assertEqual(self.rec.status().phase, "Saved")
        self.assertEqual(log.flushed, 30000)
        self.assertEqual(self.rec.status().elapsed, 600.)

    def test_full_range_paths_limits_and_vector_exports(self):
        self.rec.start()
        for index in range(4100):
            # Place an interruption exactly at the render chunk boundary.
            self.now += 3000000000 if index == 4096 else 1000000
            self.rec.receive(index, "imu_link", (-150. if index == 0 else 2., 2., 2.),
                             (6., 6., 6.))
        self.now += 10**9
        self.rec.close()
        state = self.rec.status()
        path = state.directory / "imu_data.csv"
        bounds = graph_exporter.limits(path)
        self.assertEqual(bounds, [[-150., 2.], [6., 6.]])
        blocks = list(graph_exporter.paths(path))
        self.assertEqual([len(b) for b in blocks], [4096, 6])
        self.assertTrue(graph_exporter.np.isnan(blocks[1][1]).all())
        self.assertAlmostEqual(blocks[1][2, 0] - blocks[0][-1, 0], 3)
        fig = graph_exporter.make_figure(path, state.elapsed, "test", bounds, (0, 1))
        for ax, (low, high) in zip(fig.axes, bounds):
            self.assertEqual(ax.get_xlim(), (0, state.elapsed))
            self.assertLess(ax.get_ylim()[0], low)
            self.assertGreater(ax.get_ylim()[1], high)
        fig.clear()
        recorder.export_graphs(state.directory, round(state.elapsed * 1e9), "test")
        for stem in ("accelerometer", "gyroscope", "imu_combined"):
            png = (state.directory / (stem + ".png")).read_bytes()
            self.assertTrue(png.startswith(b"\x89PNG"))
            offset = png.index(b"pHYs") + 4
            self.assertEqual(struct.unpack(">IIB", png[offset:offset + 9]), (11811, 11811, 1))
            self.assertTrue((state.directory / (stem + ".pdf")).read_bytes().startswith(b"%PDF-"))

    def test_empty_and_single_sample_figures(self):
        for count in (0, 1):
            self.rec.start()
            if count:
                self.emit()
                self.now += 10
            self.rec.close()
            path = self.rec.status().directory / "imu_data.csv"
            fig = graph_exporter.make_figure(path, self.rec.status().elapsed, "test",
                                             graph_exporter.limits(path), (0, 1))
            fig.canvas.draw()
            for ax in fig.axes:
                if count:
                    self.assertEqual(ax.get_xlim(), (0., 1e-8))
                else:
                    self.assertEqual(list(ax.get_xticks()), [0])
            fig.clear()
