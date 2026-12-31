import math
import unittest

from steering_preview import preview


class SteeringPreviewTests(unittest.TestCase):
    def test_symmetry_and_center(self):
        positions = [preview(a)['state'][0]['position'][0] for a in (0, 4.5, 0, -4.5, 0)]
        self.assertEqual(positions, [1500, 1550, 1500, 1450, 1500])

    def test_only_steering_no_offset_change(self):
        self.assertEqual(preview(0), {
            'state': [{'id': [3], 'position': [1500], 'offset': []}],
            'duration': 0.5,
        })

    def test_reject_out_of_range_and_nonfinite(self):
        for a in (math.nan, math.inf, -math.inf, -4.51, 4.51):
            with self.assertRaises(ValueError):
                preview(a)
