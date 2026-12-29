"""Check time fault handling without sleeping or publishing a clock."""
from math import tau
from types import SimpleNamespace

from mentorpi_preview.stop_logic import StopLogic


def test_paused_clock_and_recovery():
    logic = StopLogic()
    scan = SimpleNamespace(
        header=SimpleNamespace(frame_id='lidar_frame', stamp=SimpleNamespace(sec=5, nanosec=0)),
        angle_min=0., angle_increment=tau / 400, ranges=[0.9] * 400,
        range_min=0.1, range_max=10.,
    )
    for i in range(3):
        scan.header.stamp.nanosec = i * 100000000
        logic.update(scan, 1 + i / 10, 5 + i / 10)
    assert logic.output(1.2, 5.2) == ('GO', 0.05)
    assert logic.output(1.51, 5.2) == ('TIMEOUT', 0.0)
    assert logic.distance is None
    scan.header.stamp.nanosec = 300000000
    logic.update(scan, 1.6, 5.3)
    assert logic.output(1.6, 5.3) == ('CHECK', 0.0)
    logic.update(scan, 1.7, 5.3)
    assert logic.output(1.7, 5.3) == ('OLD FRAME', 0.0)
    assert logic.distance is None
