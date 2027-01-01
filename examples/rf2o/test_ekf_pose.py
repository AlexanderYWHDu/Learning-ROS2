import math
import unittest
import numpy as np

from ekf_pose import motion, observe_y, predict


class PoseTests(unittest.TestCase):
    def test_turning_jacobians(self):
        # Compare analytic derivatives with central differences away from yaw wrap.
        args = np.array([.8, .3, .72, .1, -.24])
        def step(a):
            return motion(a[:3], *a[3:], .05)
        _, F, G = step(args)
        eps = 1e-6
        numeric = np.column_stack([(step(args+d)[0]-step(args-d)[0])/(2*eps)
                                   for d in eps*np.eye(5)])
        np.testing.assert_allclose(np.column_stack((F, G)), numeric, atol=1e-9)

    def test_heading_uncertainty_is_shared_across_steps(self):
        x = np.zeros(3)
        var = math.radians(5)**2
        P = np.diag([.01**2, .01**2, var])
        for _ in range(30):
            x, P = predict(x, P, .1, 0., 1., np.zeros((2, 2)))
        self.assertAlmostEqual(P[1,1], .01**2 + 9*var)
        self.assertAlmostEqual(P[1,2], 3*var)
        self.assertAlmostEqual(P[0,0], .01**2)

    def test_correct_y_and_yaw(self):
        x, P = predict(np.zeros(3), np.diag([.01, .01, .01]), .1, 0., 1., np.zeros((2,2)))
        result, updated, K = observe_y(x, P, .1, .02**2)
        self.assertAlmostEqual(result[0], x[0])
        self.assertGreater(result[2], 0)
        self.assertLess(updated[1,1], P[1,1])
        self.assertGreaterEqual(np.linalg.eigvalsh(updated).min(), -1e-12)
        np.testing.assert_allclose(updated, updated.T, atol=1e-12)

    def test_unobserved_yaw_when_uncorrelated(self):
        result, _, gain = observe_y(np.zeros(3), np.eye(3), .1, .01)
        self.assertEqual(result[2], 0)
        self.assertEqual(gain[2], 0)

    def test_turning_noise_and_wrap(self):
        start = np.array([0., 0., math.pi - .001])
        pose, P = predict(start, np.zeros((3, 3)), .1, .2, .1, np.diag([.002**2, .01**2]))
        self.assertTrue(-math.pi < pose[2] < 0)
        self.assertGreater(P[2,2], 0)
        self.assertGreaterEqual(np.linalg.eigvalsh(P).min(), -1e-12)
