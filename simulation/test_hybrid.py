import math
import unittest

import numpy as np

from astar import Grid, inflate
from pursuit import Path, steering
from hybrid import (MAX_STEER, MIN_RADIUS, Pose, WHEELBASE, advance, center,
                    key, plan, rear, trace, wrap)


class HybridTests(unittest.TestCase):
    def setUp(self):
        free = np.ones((140, 180), dtype=bool)
        self.grid = Grid(free, .02, (-1.8, -1.4), ~free)
        self.start = Pose(-1.17, 0., 0.)

    def test_axle_conversion_and_heading_bins(self):
        p = Pose(1., 2., math.pi/2)
        np.testing.assert_allclose(rear(p), [1., 2.-WHEELBASE/2, math.pi/2])
        np.testing.assert_allclose(center(rear(p)), p)
        self.assertEqual(key(Pose(0., 0., math.pi)), key(Pose(0., 0., -math.pi)))
        self.assertNotEqual(key(p), key(Pose(1., 2., 0.)))

    def test_straight_and_quarter_circles(self):
        origin = Pose(0., 0., 0.)
        self.assertEqual(advance(origin, 0., .12), Pose(.12, 0., 0.))
        for side in (-1, 1):
            p = advance(origin, side*MAX_STEER, math.pi/2*MIN_RADIUS)
            np.testing.assert_allclose(p, [MIN_RADIUS, side*MIN_RADIUS, side*math.pi/2])

    def test_intermediate_collision_on_arc(self):
        p = rear(self.start)
        midpoint = center(advance(p, MAX_STEER, .06))
        def valid(q):
            return math.dist(midpoint[:2], q[:2]) > .015
        self.assertTrue(valid(center(p)))
        self.assertTrue(valid(center(advance(p, MAX_STEER, .12))))
        self.assertIsNone(trace(p, [(MAX_STEER, .12)], valid, .01))

    def test_search_rejects_collision_halfway_between_samples(self):
        start = rear(self.start)
        def valid(p):
            return abs(p.x - (self.start.x + .005)) > .001
        self.assertTrue(valid(center(start)))
        self.assertTrue(valid(center(advance(start, 0., .01))))
        self.assertIsNone(trace(start, [(0., .01)], valid, .01))

    def test_pursuit_uses_rear_samples_without_a_second_offset(self):
        goal = Pose(1.17, .4, math.pi/2)
        route = plan(self.grid, ~self.grid.free, self.start, goal)
        path = Path(points=[s.rear[:2] for s in route.samples])
        p = rear(self.start)
        for _ in range(800):
            xy = np.array(p[:2])
            ahead, error = path.update(xy, lookahead=.14)
            self.assertLess(error, .04)
            if path.total-path.progress < .009:
                break
            p = advance(p, steering(xy, p.yaw, ahead), .005)
        self.assertLess(math.dist(center(p)[:2], goal[:2]), .04)
        self.assertLess(abs(wrap(p.yaw-goal.yaw)), math.radians(8))

    def test_stationary_and_no_shortcut_through_wall(self):
        blocked = ~self.grid.free
        result = plan(self.grid, blocked, self.start, self.start)
        self.assertEqual(result.length, 0.)
        blocked[:, 90] = True
        with self.assertRaisesRegex(ValueError, 'No forward route'):
            plan(self.grid, blocked, self.start, Pose(.1, 0., 0.), limit=60)
        with self.assertRaisesRegex(ValueError, 'Goal'):
            plan(self.grid, blocked, self.start, Pose(0., 0., 0.))

    def test_around_table_and_arrival_heading(self):
        self.grid.free[62:80, 66:114] = False
        blocked = inflate(self.grid.free, .02, .18)
        for angle in (0., math.pi/2):
            goal = Pose(1.17, 0., angle)
            route = plan(self.grid, blocked, self.start, goal)
            np.testing.assert_allclose(center(route.samples[0].rear), self.start)
            np.testing.assert_allclose(center(route.samples[-1].rear), goal, atol=1e-8)
            self.assertGreater(len(route.expanded), 1)
            previous = route.samples[0].rear
            for p, steer, ds in route.samples[1:]:
                self.assertGreater(ds, 0.)
                self.assertLessEqual(ds, .0100001)
                self.assertLessEqual(abs(steer), MAX_STEER)
                turn = wrap(p.yaw-previous.yaw)
                self.assertAlmostEqual(turn/ds, math.tan(steer)/WHEELBASE)
                bearing = math.atan2(p.y-previous.y, p.x-previous.x)
                self.assertAlmostEqual(wrap(bearing-previous.yaw-turn/2), 0.)
                x, y = self.grid.cell(center(p)[:2])
                self.assertFalse(blocked[y, x])
                previous = p


if __name__ == '__main__':
    unittest.main()
