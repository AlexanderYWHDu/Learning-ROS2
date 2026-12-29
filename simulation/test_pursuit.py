import math
import unittest

import numpy as np

from pursuit import (LOOKAHEAD, MAX_STEER, RADIUS, WHEELBASE, Path,
                     fitted_radius, rear_axle, steering)


class TestPursuit(unittest.TestCase):
    def test_rear_axle_rotates_with_body(self):
        np.testing.assert_allclose(rear_axle(1, 2, math.pi / 2), [1, 2 - WHEELBASE / 2])

    def test_steering_in_vehicle_frame(self):
        rear = np.array([1., 1.])
        yaw = math.pi / 2
        self.assertAlmostEqual(steering(rear, yaw, [1, 2]), 0.)
        self.assertGreater(steering(rear, yaw, [0, 2]), 0.)
        self.assertLess(steering(rear, yaw, [2, 2]), 0.)
        self.assertEqual(steering(rear, yaw, rear), 0.)
        for sign in (-1, 1):
            self.assertEqual(steering(rear, 0, [1, 1 + sign * 0.01]), sign * MAX_STEER)

    def test_circle_uses_chord_for_steering(self):
        path = Path('circle')
        rear = path.points[0]
        goal, error = path.update(rear)
        self.assertEqual(error, 0.)
        self.assertFalse(path.finished(rear))
        self.assertLess(np.linalg.norm(goal - rear), LOOKAHEAD)
        expected = math.atan(WHEELBASE / RADIUS)
        self.assertAlmostEqual(steering(rear, 0, goal), expected, delta=0.0001)
        self.assertAlmostEqual(fitted_radius(path.points), RADIUS)

    def test_eight_crossing_keeps_current_branch(self):
        path = Path('eight')
        for i, distance in enumerate(np.linspace(0, path.total, 201)):
            rear = path.at(distance)
            goal, error = path.update(rear)
            self.assertAlmostEqual(path.progress, distance)
            self.assertAlmostEqual(error, 0.)
            self.assertEqual(path.finished(rear), i == 200)
            if i == 100:
                self.assertLess(goal[0], 0.)
        np.testing.assert_allclose(goal, path.points[-1])

    def test_progress_does_not_reverse_with_noise(self):
        path = Path('s')
        path.update(path.at(0.10))
        path.update(path.at(0.09))
        self.assertAlmostEqual(path.progress, 0.10)

    def test_custom_route_lookahead_and_stop(self):
        path = Path(points=[(-.2, .3), (-.1, .3), (.1, .3)])
        ahead, error = path.update(np.array([-.20, .31]), lookahead=.14)
        np.testing.assert_allclose(ahead, [-.06, .3])
        self.assertAlmostEqual(error, .01)
        for x in (-.10, 0., .095):
            ahead, _ = path.update(np.array([x, .3]), lookahead=.14)
        np.testing.assert_allclose(ahead, [.1, .3])
        self.assertTrue(path.finished(np.array([.095, .3])))

    def test_reject_degenerate_path(self):
        for points in [[], [(1., 0.)], [(0., 0.), (0., 0.)], [(1., 1.), (math.nan, 1.)]]:
            with self.assertRaises(ValueError):
                Path(points=points)


if __name__ == '__main__':
    unittest.main()
