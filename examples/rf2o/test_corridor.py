import math
import unittest

import numpy as np

from corridor import SCENES, match, pairs, rms_cm, scan


class CorridorTests(unittest.TestCase):
    def test_parallel_scans_are_identical_for_axial_translation(self):
        initial = scan('parallel', (0, 0, 0))[0]
        moved = scan('parallel', (.2, 0, 0))[0]
        np.testing.assert_array_equal(initial, moved)
        for x in [0, .2, .4]:
            self.assertAlmostEqual(rms_cm(pairs('parallel'), (x, 0, 0)), 0.)

    def test_only_axial_motion_is_unobservable(self):
        pose = (.2, .04, math.radians(3))
        result, rank = match(pairs('parallel', pose))
        self.assertEqual(rank, 2)
        self.assertTrue(np.isnan(result[0]))
        np.testing.assert_allclose(result[1:], pose[1:], atol=1e-8)

    def test_end_and_recess_constrain_three_directions(self):
        for scene in ('end', 'recess'):
            pose = (.2, -.05, math.radians(-3))
            result, rank = match(pairs(scene, pose))
            self.assertEqual(rank, 3)
            np.testing.assert_allclose(result, pose, atol=1e-8)

    def test_relative_sensitivity(self):
        costs = [rms_cm(pairs(s), (0., 0., 0.)) for s in SCENES]
        self.assertGreater(costs[1], costs[2])
        self.assertGreater(costs[2], costs[0])
