import math
import unittest

from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker

from sector import nearest_in_sector
from view import make_markers


class SectorTest(unittest.TestCase):
    def setUp(self):
        self.scan = LaserScan()
        self.scan.angle_increment = math.tau / 400
        self.scan.range_min, self.scan.range_max = 0.1, 10.0
        self.scan.ranges = [math.nan] * 400

    def test_wrap_and_side(self):
        self.scan.ranges[399] = 0.36
        self.scan.ranges[100] = 0.2
        self.scan.ranges[5] = 0.8
        distance, angle = nearest_in_sector(self.scan, 0, math.pi / 6)
        self.assertAlmostEqual(distance, 0.36)
        self.assertAlmostEqual(math.degrees(angle), -0.9, places=4)

    def test_missing(self):
        self.scan.ranges = [math.nan, math.inf, -math.inf, 0.0, 12.0]
        hit = nearest_in_sector(self.scan, 0, math.pi / 6)
        self.assertIsNone(hit)
        markers = make_markers(self.scan, 0, math.pi / 6, 0.5, hit, 'UNKNOWN')
        self.assertEqual(markers.markers[2].action, Marker.DELETE)

    def test_offset_and_boundary(self):
        self.scan.angle_min = -math.pi
        self.scan.ranges[300] = 0.5
        self.scan.ranges[301] = 0.2
        distance, angle = nearest_in_sector(self.scan, math.radians(60), math.pi / 6)
        self.assertEqual(distance, 0.5)
        self.assertAlmostEqual(angle, math.pi / 2, places=5)

    def test_window_changes(self):
        self.scan.ranges[0] = 0.9
        self.scan.ranges[100] = 0.22
        for half, expected in [(30, 0.9), (100, 0.22)]:
            hit = nearest_in_sector(self.scan, 0, math.radians(half))
            self.assertAlmostEqual(hit[0], expected)


if __name__ == '__main__':
    unittest.main()
