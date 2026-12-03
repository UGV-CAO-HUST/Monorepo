import unittest
from ugv_ground_station.teleoperation import Keyboard


class KeyboardTest(unittest.TestCase):
    def test_deadman_conflicts_and_disable(self):
        k = Keyboard()
        k.key("W", True)
        self.assertFalse(k.keys)
        k.enabled = True
        for key in ("Space", "W", "A"):
            k.key(key, True)
        self.assertEqual(k.command(True)[:3], (.2,.5,True))
        for key in ("S","D"):
            k.key(key, True)
        self.assertEqual(k.command(True)[:2], (0,0))
        for key in ("W","A"):
            k.key(key, False)
        self.assertEqual(k.command(True)[:2], (-.2,-.5))
        k.key("Space", False)
        self.assertEqual(k.command(True)[:3], (0,0,False))
        k.emergency()
        self.assertTrue(k.command(True)[3])
        k.disable()
        self.assertTrue(k.stop)
        k.request_reset()
        self.assertEqual(k.command(True), (0,0,False,False,True))
