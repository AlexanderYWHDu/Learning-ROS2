from contextlib import redirect_stdout
import io
import unittest

from motor_watchdog import BoardModel, COMMAND_MS, link_demo, motor_targets, run_process_demo


class MotorTests(unittest.TestCase):
    def test_sender_exits_without_a_stop_request(self):
        with redirect_stdout(io.StringIO()):
            self.assertGreaterEqual(run_process_demo(), COMMAND_MS)

    def test_against_in_memory_mentorpi_results(self):
        for speed, angle, expected in [
            (0., 0., (0., 0.)),
            (0.05, 0., (-0.237545, 0.237545)),
            (-0.05, 0., (0.237545, -0.237545)),
            (0.05, 9., (-0.220290, 0.254800)),
            (0.05, -9., (-0.254800, 0.220290)),
        ]:
            for rps, reference in zip(motor_targets(speed, angle), expected):
                self.assertAlmostEqual(rps, reference, delta=0.000001)

    def test_no_frame_vs_stop(self):
        board = BoardModel(None)
        self.assertEqual(board.tick(0, 0.05), 0.05)
        self.assertEqual(board.tick(2000), 0.05)
        self.assertEqual(board.tick(2001, 0.0), 0.)

    def test_timeout_counted_from_last_board_frame(self):
        board = BoardModel(300)
        board.tick(0, 0.05)
        board.tick(200, 0.05)
        self.assertEqual(board.tick(499), 0.05)
        self.assertEqual(board.tick(500), 0.)
        self.assertEqual(board.tick(800), 0.)

    def test_two_layers(self):
        trace = {t: values for t, *values in link_demo()}
        self.assertEqual(trace[200], [0.05, 0.05, 0.05])
        self.assertEqual(trace[250], [0., 0.05, 0.05])
        self.assertEqual(trace[450], [0., 0.05, 0.05])
        self.assertEqual(trace[500], [0., 0.05, 0.])
