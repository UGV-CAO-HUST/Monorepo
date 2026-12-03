import unittest
from threading import Thread

from ugv_ground_station.telemetry.imu_buffer import ImuBuffer, Measurement


def sample(t):
    return Measurement(t, int(t * 1e9), "imu_link", (t, t + 1, t + 2), (-t, -t - 1, -t - 2))


class BufferTest(unittest.TestCase):
    def test_stream_states_and_timing(self):
        b = ImuBuffer()
        self.assertEqual(b.snapshot(now=0).status, "Waiting for data")
        for t in (0, 0.018, 0.040):
            b.append(sample(t))
        live = b.snapshot(now=0.04)
        self.assertEqual(live.status, "Receiving data")
        self.assertAlmostEqual(live.hz, 50)
        self.assertAlmostEqual(live.jitter_s, .002)
        self.assertIsNone(live.age_s)
        self.assertEqual(b.snapshot(now=.55).status, "Stale data")
        self.assertEqual(b.snapshot(now=2.05).status, "Disconnected")
        b.append(sample(3))
        self.assertEqual(b.snapshot(now=3).status, "Receiving data")
        self.assertIsNone(b.snapshot(now=3).hz)
        b.clear_history()
        self.assertEqual(b.snapshot(now=3).history, ())
        self.assertEqual(b.snapshot(now=3).count, 4)

    def test_coherent_bounded_snapshots_during_writes(self):
        b = ImuBuffer(capacity=32)

        def fill():
            for i in range(5000):
                b.append(sample(i / 100))

        writer = Thread(target=fill)
        writer.start()
        observations = 0
        while writer.is_alive() or observations == 0:
            s = b.snapshot(now=50, window=60)
            self.assertLessEqual(len(s.history), 32)
            for v in s.history:
                self.assertEqual(v.acceleration, tuple(-x for x in v.angular_velocity))
            observations += 1
        writer.join()
        self.assertEqual(b.snapshot(now=50).count, 5000)
        self.assertEqual(len(b.snapshot(now=50).history), 32)
        self.assertEqual(len(b.snapshot(now=50, window=.05).history), 5)
