import math
import unittest

from pose_fusion import PoseFusion

SMALL = (.001, .001, .002)


class FusionTests(unittest.TestCase):
    def setUp(self):
        self.f = PoseFusion()
        for i in range(11):
            self.f.push(i/10, (i/10, 0., 0.))

    def test_delayed_fix_is_propagated_in_map_frame(self):
        for t in (.5, .6, .75):
            self.assertIsNone(self.f.current())
            self.assertTrue(self.f.correct(t, (1., 2.+t, math.pi/2), SMALL))
        x, y, yaw = self.f.current()
        self.assertAlmostEqual(x, 1.)
        self.assertAlmostEqual(y, 3.)
        self.assertAlmostEqual(yaw, math.pi/2)

    def test_reject_unsafe_fixes(self):
        for stamp, p, cov in [(-.1, (0., 0., 0.), SMALL), (1.1, (0., 0., 0.), SMALL),
                              (.2, (math.nan, 0., 0.), SMALL),
                              (.3, (0., 0., 0.), (.01, .01, .01))]:
            self.assertFalse(self.f.correct(stamp, p, cov))
        for t in (.4, .5, .6):
            self.assertTrue(self.f.correct(t, (t, 0., 0.), SMALL))
        for stamp, x in [(.5, .5), (.6, .6), (.8, 1.3)]:
            self.assertFalse(self.f.correct(stamp, (x, 0., 0.), SMALL))
        self.assertEqual(self.f.count, 3)
        self.f.push(1.41, (1.41, 0., 0.))
        self.assertIsNone(self.f.current())

    def test_reject_gap_in_odometry(self):
        self.f.push(1.5, (1.5, 0., 0.))
        self.assertFalse(self.f.correct(1.2, (1.2, 0., 0.), SMALL))

    def test_reacquire_after_outage(self):
        for t in (.2, .3, .4):
            self.assertTrue(self.f.correct(t, (t, 0., 0.), SMALL))
        self.assertIsNotNone(self.f.current())
        for i in range(11, 17):
            t = i/10
            self.f.push(t, (t, 0., 0.))
            if i >= 14:
                self.assertTrue(self.f.correct(t, (t, 0., 0.), SMALL))
            if 13 <= i < 16:
                self.assertIsNone(self.f.current())
        self.assertIsNotNone(self.f.current())


if __name__ == '__main__':
    unittest.main()
