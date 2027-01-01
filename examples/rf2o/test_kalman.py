import unittest

import numpy as np

from kalman import correct, corridor_update, predict


class KalmanTests(unittest.TestCase):
    def test_exercise(self):
        x, p = predict(0, 1, 20, 3)
        self.assertEqual((x, p), (20, 4))
        mean, var, k = correct(x, p, 30, 100)
        self.assertAlmostEqual(k, 1/26)
        self.assertAlmostEqual(mean, 20+10/26)
        self.assertAlmostEqual(var, 100/26)

    def test_equal_variances(self):
        self.assertEqual(correct(20, 4, 30, 4), (25, 2, .5))

    def test_invalid_uncertainty(self):
        with self.assertRaises(ValueError):
            predict(0, 1, 20, -1)
        with self.assertRaises(ValueError):
            correct(0, 1, 20, 0)

    def test_rotated_hallway(self):
        for angle, expected in [(0, [0, 8]), (45, [0, 0]), (90, [8, 0])]:
            x, p = corridor_update(np.zeros(2), np.eye(2)*4, np.array([10., 10.]),
                                   angle, None, 1.)
            np.testing.assert_allclose(x, expected, atol=1e-12)
            np.testing.assert_allclose(np.linalg.eigvalsh(p), [.8, 4.])
            if angle == 45:
                np.testing.assert_allclose(p, [[2.4, 1.6], [1.6, 2.4]])

    def test_anisotropic_observation(self):
        x, p = corridor_update(np.zeros(2), np.eye(2)*4, np.array([10., 10.]),
                               90, 10., 1.)
        np.testing.assert_allclose(x, [8., 10/26])
        np.testing.assert_allclose(p, np.diag([.8, 100/26]), atol=1e-12)
