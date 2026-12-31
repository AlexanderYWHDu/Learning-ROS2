import math
import unittest

from authority import PreviewGate, Request


class AuthorityTests(unittest.TestCase):
    def setUp(self):
        self.gate = PreviewGate()

    def send(self, ms, speed, source='auto', **kwargs):
        return self.gate.step(ms, 'GO', [Request(source, ms, speed)], **kwargs)

    def start(self):
        self.assertEqual(self.send(0, 0., arm='auto'), ('ARMED', 0.))
        self.assertEqual(self.send(50, 0.05), ('PREVIEW', 0.05))

    def test_no_motion_on_arming(self):
        self.assertEqual(self.send(0, 0.05), ('LOCKED', 0.))
        self.assertEqual(self.send(50, 0.05, arm='auto'), ('NEED_FRESH_ZERO', 0.))
        self.assertEqual(self.send(100, 0., 'other', arm='other'), ('NEED_FRESH_ZERO', 0.))

    def test_conflict_both_orders(self):
        pair = [Request('auto', 100, 0.), Request('manual', 100, 0.08)]
        for batch in (pair, pair[::-1]):
            self.gate = PreviewGate()
            self.start()
            self.assertEqual(self.gate.step(100, 'GO', batch), ('CONFLICT', 0.))
            self.assertEqual(self.send(150, 0.05), ('LOCKED', 0.))

    def test_competing_source_alone(self):
        self.start()
        self.assertEqual(self.send(100, 0.07, 'manual'), ('CONFLICT', 0.))

    def test_timeout_and_rearm(self):
        self.start()
        self.assertEqual(self.gate.step(299, 'GO'), ('PREVIEW', 0.05))
        self.assertEqual(self.gate.step(300, 'GO'), ('CMD_TIMEOUT', 0.))
        self.assertEqual(self.send(350, 0.05), ('LOCKED', 0.))
        self.assertEqual(self.send(400, 0., 'manual', arm='manual'), ('ARMED', 0.))
        self.assertEqual(self.send(450, 0.05, 'manual'), ('PREVIEW', 0.05))

    def test_new_request_does_not_hide_a_gap(self):
        self.start()
        self.assertEqual(self.send(350, 0.05), ('CMD_TIMEOUT', 0.))

    def test_relay_restamping_hides_controller_failure(self):
        self.start()
        direct = PreviewGate()
        direct.step(0, 'GO', [Request('auto', 0, 0.)], arm='auto')
        direct.step(50, 'GO', [Request('auto', 50, 0.05)])
        # Controller exits at 50 ms. Only the faulty relay invents new stamps.
        for ms in range(100, 301, 50):
            self.assertEqual(self.send(ms, 0.05), ('PREVIEW', 0.05))
            observed = direct.step(ms, 'GO')
        self.assertEqual(observed, ('CMD_TIMEOUT', 0.))

    def test_scan_faults(self):
        for state in ('WAIT', 'NEAR', 'UNKNOWN', 'TIMEOUT', 'STALE', 'CHECK', 'HOLD', 'OLD FRAME'):
            self.gate = PreviewGate()
            self.start()
            self.assertEqual(self.gate.step(100, state), ('SCAN_BLOCKED', 0.))
            self.assertEqual(self.send(150, 0.05), ('LOCKED', 0.))

    def test_stop_and_time_reversal(self):
        self.start()
        self.assertEqual(self.send(100, 0.05, stop=True), ('STOP', 0.))
        self.assertEqual(self.send(150, 0.05), ('LOCKED', 0.))
        self.assertEqual(self.send(120, 0.), ('CLOCK_ERROR', 0.))

    def test_limits_and_bad_input(self):
        self.start()
        self.assertEqual(self.send(75, 0.5), ('PREVIEW', 0.1))
        self.assertEqual(self.send(100, 0.), ('ZERO', 0.))
        for stamp, speed in [(50, 0.05), (101, 0.05), (100, math.nan),
                             (100, math.inf), (100, -0.05)]:
            self.gate = PreviewGate()
            self.start()
            cmd = Request('auto', stamp, speed)
            self.assertEqual(self.gate.step(100, 'GO', [cmd]), ('INVALID', 0.))
            self.assertIsNone(self.gate.owner)


if __name__ == '__main__':
    unittest.main()
