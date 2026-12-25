import math
import unittest
from types import SimpleNamespace as Obj

from stop_logic import StopLogic


class TestStop(unittest.TestCase):
    def setUp(self):
        self.logic = StopLogic()
        self.time = 1.0

    def feed(self, distance, delay=0, advance=0.1, modify=None):
        self.time += advance
        stamp = Obj(sec=0, nanosec=round((self.time - delay) * 1e9))
        scan = Obj(header=Obj(frame_id='lidar_frame', stamp=stamp),
                   angle_min=0., angle_increment=math.tau/400,
                   range_min=0.1, range_max=10., ranges=[distance]*400)
        if modify:
            modify(scan)
        self.logic.update(scan, self.time, self.time)
        return self.logic.output(self.time, self.time)

    def allow(self):
        self.assertEqual(self.feed(1.), ('CHECK', 0.0))
        self.assertEqual(self.feed(1.), ('CHECK', 0.0))
        self.assertEqual(self.feed(1.), ('GO', 0.05))

    def test_hold_and_recovery(self):
        self.assertEqual(self.logic.output(1, 1), ('WAIT', 0.0))
        self.allow()
        self.assertEqual(self.feed(0.6), ('GO', 0.05))
        self.assertEqual(self.feed(0.5), ('NEAR', 0.0))
        self.assertEqual(self.feed(0.6), ('HOLD', 0.0))
        self.allow()

    def test_obstacle_over_wrap(self):
        self.allow()
        self.assertEqual(self.feed(1., modify=lambda s: s.ranges.__setitem__(399, 0.18)),
                         ('NEAR', 0.0))

    def test_bad_data(self):
        self.allow()
        for r in (math.nan, math.inf, 0., 11.):
            self.assertEqual(self.feed(r), ('UNKNOWN', 0.0))
        def missing(scan):
            scan.ranges[:12] = [math.nan]*12
        self.assertEqual(self.feed(1., modify=missing), ('UNKNOWN', 0.0))

    def test_stale_and_duplicates(self):
        self.allow()
        self.assertEqual(self.feed(1., advance=0), ('OLD FRAME', 0.0))
        self.assertEqual(self.feed(1., delay=0.4), ('STALE', 0.0))
        self.assertEqual(self.feed(1., delay=-0.2), ('STALE', 0.0))

    def test_loss(self):
        self.allow()
        self.assertEqual(self.logic.output(self.time + 0.31, self.time + 0.31),
                         ('TIMEOUT', 0.0))
        self.assertEqual(self.feed(1., advance=0.4), ('CHECK', 0.0))

    def test_wrong_frame(self):
        self.allow()
        self.assertEqual(self.feed(1., modify=lambda s: setattr(s.header, 'frame_id', 'other')),
                         ('UNKNOWN', 0.0))


if __name__ == '__main__':
    unittest.main()
