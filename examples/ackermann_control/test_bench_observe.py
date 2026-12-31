import unittest
from types import SimpleNamespace

from bench_observe import REAR, peak, rear_velocities


class BenchObservationTests(unittest.TestCase):
    def test_empty_is_not_stopped(self):
        self.assertIsNone(rear_velocities(SimpleNamespace(name=REAR, velocity=[])))
        self.assertEqual(peak([]), 'UNKNOWN')

    def test_stationary_samples_are_valid(self):
        self.assertEqual(rear_velocities(SimpleNamespace(name=REAR, velocity=[0, 0])), (0, 0))
        self.assertEqual(peak([0, 0]), '0.0000')

    def test_wheel_names_determine_order(self):
        msg = SimpleNamespace(name=['front', REAR[1], REAR[0]], velocity=[0, 1, -2])
        self.assertEqual(rear_velocities(msg), (-2, 1))

    def test_bad_feedback(self):
        for names, values in [(REAR, [0]), (REAR, [float('nan'), 0]),
                              ([REAR[0], REAR[0]], [0, 0]), (['front'], [0])]:
            self.assertIsNone(rear_velocities(SimpleNamespace(name=names, velocity=values)))
        self.assertEqual(peak([0, float('inf')]), 'UNKNOWN')
