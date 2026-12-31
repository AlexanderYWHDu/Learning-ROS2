import math
from types import SimpleNamespace
import unittest

from probe import N, STEP, centered, room


class GridTests(unittest.TestCase):
    def setUp(self):
        self.scan = SimpleNamespace(angle_min=0., angle_max=(N - 1) * STEP,
                                    angle_increment=STEP, time_increment=.00025,
                                    ranges=list(room(0)), intensities=list(range(N)))

    def test_centered(self):
        out = centered(self.scan)
        self.assertEqual(len(out.ranges), 399)
        self.assertAlmostEqual(out.angle_min, -out.angle_max)
        self.assertEqual(out.intensities[199], 0)
        self.assertNotIn(200, out.intensities)
        self.assertEqual(out.time_increment, 0.)
        self.assertEqual(len(self.scan.ranges), 400)
        for i, source in enumerate(out.intensities):
            theta = out.angle_min + i * out.angle_increment
            self.assertAlmostEqual(math.cos(theta - source * STEP), 1.)
            self.assertEqual(out.ranges[i], self.scan.ranges[source])

    def test_known_translation(self):
        moved = list(room(.2))
        self.assertAlmostEqual(moved[0], 2.3)
        self.assertAlmostEqual(moved[100], 2.)
        self.assertAlmostEqual(moved[200], 1.7)
        self.assertAlmostEqual(moved[300], 1.)

    def test_already_centered_or_short(self):
        for field, wrong in [('angle_min', -math.pi), ('angle_max', 2*math.pi),
                             ('ranges', [0] * 399), ('angle_increment', -STEP),
                             ('intensities', [0])]:
            with self.subTest(field=field):
                with self.assertRaises(ValueError):
                    centered(SimpleNamespace(**{**vars(self.scan), field: wrong}))

    def test_missing_intensity(self):
        self.scan.intensities = []
        self.assertEqual(centered(self.scan).intensities, [])
