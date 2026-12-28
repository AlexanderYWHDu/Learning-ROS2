"""Run from the repository root with python simulation/test_drift.py."""
import math
import unittest

from drift_model import advance, align, interpolate, wrap


class DriftModelTests(unittest.TestCase):
    def test_no_bias_reproduces_motion_with_heading_wrap(self):
        a = (1., 2., math.pi - .1)
        b = (.7, 1.97, -math.pi + .02)
        for value, expected in zip(advance(a, b, a, 1., 0.), b):
            self.assertAlmostEqual(value, expected)

    def test_one_metre_injects_bias_once(self):
        start = (0., 0., 0.)
        next_pose = (1., 0., 0.)
        x, y, yaw = advance(start, next_pose, start)
        self.assertAlmostEqual(math.hypot(x, y), 1.05)
        self.assertAlmostEqual(math.degrees(yaw), 3.)
        self.assertEqual(advance(next_pose, next_pose, (x, y, yaw)), (x, y, yaw))

    def test_travel_uses_accumulated_heading(self):
        x, y, _ = advance((0, 0, 0), (1, 0, 0), (0, 0, math.pi/2), 1., 0.)
        self.assertAlmostEqual(x, 0.)
        self.assertAlmostEqual(y, 1.)

    def test_time_interpolation_takes_shorter_turn(self):
        a, b = (0, 0, math.radians(179)), (1, 2, math.radians(-179))
        x, y, yaw = interpolate(a, b, .5)
        self.assertEqual((x, y), (.5, 1.))
        self.assertAlmostEqual(abs(yaw), math.pi)
        self.assertAlmostEqual(math.degrees(wrap(b[2]-a[2])), 2.)

    def test_fixed_frame_alignment(self):
        x, y, yaw = align((2, 2, 0), (1, 2, 0), (3, 4, math.pi/2))
        self.assertAlmostEqual(x, 3.)
        self.assertAlmostEqual(y, 5.)
        self.assertAlmostEqual(yaw, math.pi/2)


if __name__ == '__main__':
    unittest.main()
