import math
from types import SimpleNamespace
import unittest
from ugv_control.policy import Controller


class PolicyTest(unittest.TestCase):
    def setUp(self):
        self.c = Controller(.2, .1, .5, .5, 2., 200, 50)

    def send(self, now, t=0., s=0., source="a", enabled=True, stop=False, reset=False, age=0.):
        msg = SimpleNamespace(throttle=t, steering=s, enabled=enabled,
                              emergency_stop=stop, reset_stop=reset)
        self.c.receive(msg, source, round((now-age)*1e9), round(now*1e9), now)
        return self.c.output(now)

    def test_limits_conflict_watchdog_and_fresh_arm(self):
        self.assertFalse(self.send(1, 1)[2])
        self.assertTrue(self.send(1.01)[2])
        self.send(1.02, 1., -1.)
        for i in range(1, 51):
            pos = self.send(1.02+i*.02, 1., -1.)
        self.assertEqual(pos[:2], (.2,-.5))
        self.assertTrue(self.send(2.03, source="b", enabled=False)[2])
        self.assertFalse(self.c.output(2.23)[2])
        self.assertFalse(self.send(2.24, 1.)[2])
        self.assertTrue(self.send(2.25)[2])
        self.assertFalse(self.send(2.26, math.nan)[2])
        self.assertFalse(self.send(2.27, age=.9)[2])

    def test_timestamp_tolerance_and_receipt_timeout(self):
        for age in (-.800000001, -.800, -.541, -.1215, .541, .800, .800000001):
            with self.subTest(age=age):
                self.c = Controller(.2, .1, .5, .5, 2., 200, 50)
                accepted = abs(age) <= .800
                self.assertEqual(self.send(1, age=age)[2], accepted)
                self.assertEqual(self.c.output(1.199)[2], accepted)
                self.assertFalse(self.c.output(1.201)[2])

    def test_stop_reset_neutral_and_slew(self):
        self.send(1)
        self.assertAlmostEqual(self.send(1.02, 1)[0], .01)
        self.assertTrue(self.send(1.03, source="b", stop=True)[3])
        self.assertTrue(self.send(1.04)[3])
        self.assertTrue(self.send(1.05, 1., enabled=False, reset=True)[3])
        self.assertTrue(self.send(1.06, enabled=False, reset=True)[4])
        self.assertFalse(self.send(1.07, 1.)[2])
        self.assertTrue(self.send(1.08)[2])
