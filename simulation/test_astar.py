import math
from pathlib import Path
import tempfile
import unittest

import numpy as np
from PIL import Image

from astar import Grid, astar, inflate, octile


class PlannerTests(unittest.TestCase):
    def test_trinary_map_and_coordinates(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            Image.fromarray(np.array([[0, 205, 254], [254, 254, 0]], dtype=np.uint8)).save(path / 'map.pgm')
            config = path / 'map.yaml'
            config.write_text('image: map.pgm\nmode: trinary\nresolution: 0.2\n'
                              'origin: [-1.0, 0.5, 0]\nnegate: 0\n'
                              'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
            grid = Grid.load(config)
        self.assertEqual(grid.cell((-.9, .6)), (0, 0))
        self.assertEqual(grid.cell((-1.01, .6)), (-1, 0))
        self.assertTrue(grid.free[0, 0])
        self.assertTrue(grid.unknown[1, 1])
        self.assertFalse(grid.free[1, 1])
        for cell in [(0, 0), (1, 0), (2, 1)]:
            self.assertEqual(grid.cell(grid.world(cell)), cell)

    def test_free_grid_cost(self):
        result = astar(np.zeros((5, 8), bool), (0, 0), (7, 4))
        self.assertAlmostEqual(result.cost, 4*math.sqrt(2) + 3)
        self.assertAlmostEqual(result.cost, octile((0, 0), (7, 4)))

    def test_no_diagonal_shortcut(self):
        blocked = np.array([[False, True], [False, False]])
        self.assertEqual(astar(blocked, (0, 0), (1, 1)).cost, 2)
        blocked[1, 0] = True
        with self.assertRaisesRegex(ValueError, 'No route'):
            astar(blocked, (0, 0), (1, 1))

    def test_endpoint_checks(self):
        blocked = np.eye(4, dtype=bool)
        with self.assertRaisesRegex(ValueError, 'Start outside'):
            astar(blocked, (-1, 2), (0, 1))
        with self.assertRaisesRegex(ValueError, 'Goal in obstacle'):
            astar(blocked, (0, 1), (2, 2))
        result = astar(blocked, (0, 1), (0, 1))
        self.assertEqual(result.path, [(0, 1)])
        self.assertEqual(result.cost, 0)

    def test_inflation_includes_map_edges_and_narrow_door(self):
        free = np.ones((13, 17), bool)
        free[:, 8] = False
        free[6, 8] = True
        a, b = (4, 6), (12, 6)
        self.assertEqual(astar(inflate(free, .1, 0), a, b).cost, 8.)
        blocked = inflate(free, .1, .14)
        self.assertTrue(blocked[0].all())
        self.assertTrue(blocked[:, 0].all())
        self.assertFalse(blocked[6, 4])
        with self.assertRaisesRegex(ValueError, 'No route'):
            astar(blocked, a, b)
        with self.assertRaises(ValueError):
            inflate(free, .1, -1)

    def test_optimal_cost_and_valid_edges(self):
        rng = np.random.default_rng(42)
        for _ in range(20):
            blocked = rng.random((14, 20)) < .22
            blocked[0, :] = blocked[:, -1] = False
            start, goal = (0, 0), (19, 13)
            route = astar(blocked, start, goal)
            reference = astar(blocked, start, goal, lambda *_: 0.)
            self.assertAlmostEqual(route.cost, reference.cost)
            self.assertEqual((route.path[0], route.path[-1]), (start, goal))
            for (x, y), (nx, ny) in zip(route.path, route.path[1:]):
                self.assertEqual(max(abs(nx-x), abs(ny-y)), 1)
                self.assertFalse(blocked[ny, nx] or blocked[y, nx] or blocked[ny, x])


if __name__ == '__main__':
    unittest.main()
