import math
import unittest

from model import MAX_SPEED, MAX_STEER_DEG, Motion, TIMEOUT, compute


class TestModel(unittest.TestCase):
    def test_straight(self):
        self.assertEqual(compute(0.08, 0), Motion(0.08, 0, 0, 0.08, 0.08))

    def test_left(self):
        left = compute(0.1, 20)
        self.assertAlmostEqual(left.yaw_rate, 0.251, places=3)
        self.assertAlmostEqual(left.left, 0.0833, places=4)
        self.assertAlmostEqual(left.right, 0.1167, places=4)

    def test_mirror_and_saturation(self):
        a, b = compute(2, 35), compute(2, -35)
        self.assertEqual(a.speed, MAX_SPEED)
        self.assertEqual(b.steer_deg, -MAX_STEER_DEG)
        self.assertEqual(a.yaw_rate, -b.yaw_rate)
        self.assertEqual(a.left, b.right)

    def test_reverse(self):
        self.assertLess(compute(-0.1, 20).yaw_rate, 0)

    def test_no_spin(self):
        self.assertEqual(compute(0, 20), Motion())

    def test_expiry(self):
        self.assertGreater(compute(0.1, 20, TIMEOUT - 0.001).speed, 0)
        self.assertEqual(compute(0.1, 20, TIMEOUT), Motion())
        self.assertEqual(compute(0.1, 20, -0.1), Motion())

    def test_non_finite(self):
        for value in (math.nan, math.inf, -math.inf):
            self.assertEqual(compute(value, 20), Motion())
            self.assertEqual(compute(0.1, value), Motion())
            self.assertEqual(compute(0.1, 20, value), Motion())


if __name__ == '__main__':
    unittest.main()
