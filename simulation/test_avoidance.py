import math
from types import SimpleNamespace
import unittest

import numpy as np

from astar import Grid, inflate
from avoidance import Gate, distance, new_returns, project, temporary_mask


class AvoidanceTests(unittest.TestCase):
    def test_follow_curve_and_ignore_table_outside_corridor(self):
        pose = (0., 0., 0.)
        path = np.array([[.2, 0.], [.35, .12], [.4, .3]])
        points = np.array([[.4, 0.3], [.15, -.19]])
        self.assertAlmostEqual(distance(points, pose, path), .5)
        self.assertTrue(math.isinf(distance(points[1:], pose, path)))

    def test_projection_and_blind_sector(self):
        scan = SimpleNamespace(angle_increment=math.tau/400, angle_min=0.,
                               header=SimpleNamespace(frame_id='lidar_frame'),
                               range_min=.1, range_max=10., ranges=[2.]*400)
        scan.ranges[0] = .5
        np.testing.assert_allclose(project(scan, (1., 2., math.pi/2)), [[1., 2.5]])
        scan.ranges[:10] = [math.inf]*10
        self.assertIsNone(project(scan, (0., 0., 0.)))

    def test_stop_clear_frames_and_age(self):
        gate = Gate()
        for i in range(3):
            gate.update(i*.1, .81)
        self.assertEqual(gate.tick(.2, 0.), ('SLOW', .045))
        gate.update(.3, .47)
        self.assertEqual(gate.tick(.31, .03)[1], 0.)
        gate.update(.4, .72)
        gate.update(.5, .81)
        gate.update(.6, .85)
        for _ in range(5):
            self.assertEqual(gate.tick(.63, 0.)[1], 0.)
        gate.update(.7, .91)
        self.assertEqual(gate.tick(.71, 0.), ('CLEAR', .09))
        self.assertEqual(gate.tick(1.01, .09), ('NO SCAN', 0.))

    def test_old_frames_do_not_release(self):
        gate = Gate()
        gate.update(1., .35)
        for _ in range(4):
            gate.update(1., math.inf)
        self.assertEqual(gate.tick(1.01, 0.)[1], 0.)

    def test_wait_measured_from_standstill(self):
        gate = Gate()
        for i in range(61):
            gate.update(i*.1, .48)
            state, cap = gate.tick(i*.1, .02 if i<10 else 0.)
            self.assertEqual(cap, 0.)
            self.assertEqual(state, 'WAITING' if i < 60 else 'REPLAN')

    def test_shadow_only_changes_temporary_grid(self):
        free = np.ones((100, 100), dtype=bool)
        free[:, 90] = False
        grid = Grid(free, .02, (-1., -1.), ~free)
        known = inflate(free, .02, .065)
        points = new_returns(grid, known, np.array([[0., .1], [0., 0.], [0., -.1], [.79, .1]]))
        self.assertEqual(len(points), 3)
        mask = temporary_mask(grid, points, (-.5, 0., 0.))
        self.assertTrue(mask[50, 62])
        self.assertFalse(mask[50, 25])
        self.assertTrue(grid.free[50, 62])


if __name__ == '__main__':
    unittest.main()
