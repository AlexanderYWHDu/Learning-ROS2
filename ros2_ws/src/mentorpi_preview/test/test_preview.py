"""Exercise the same scan callback, timer and diagnostic message used on the car."""
import math
import time

from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from mentorpi_preview.node import StopPreview


def test_preview_graph_and_dropout(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '96')
    rclpy.init(args=['--ros-args', '-r', 'scan:=/test/preview_scan'])
    preview = StopPreview()
    probe = rclpy.create_node('preview_probe')
    executor = SingleThreadedExecutor()
    executor.add_node(preview)
    executor.add_node(probe)
    messages = []
    probe.create_subscription(DiagnosticArray, '/mentorpi/preview/stop',
                              lambda msg: messages.append(msg.status[0]), 1)
    publisher = probe.create_publisher(LaserScan, '/test/preview_scan', qos_profile_sensor_data)
    scan = LaserScan()
    scan.header.frame_id = 'lidar_frame'
    scan.angle_increment = math.tau / 400
    scan.angle_max = scan.angle_increment * 399
    scan.range_min, scan.range_max = 0.1, 10.

    def expect(distance, state, speed):
        messages.clear()
        end = time.monotonic() + 3.0
        next_scan = 0
        while time.monotonic() < end:
            if distance is not None and time.monotonic() >= next_scan:
                scan.ranges = [distance] * 400
                scan.header.stamp = probe.get_clock().now().to_msg()
                publisher.publish(scan)
                next_scan = time.monotonic() + 0.1
            executor.spin_once(timeout_sec=0.02)
            if messages and messages[-1].message == state:
                values = {v.key: v.value for v in messages[-1].values}
                assert float(values['preview_mps']) == speed
                if distance is None or not math.isfinite(distance):
                    assert values['nearest_m'] == 'unknown'
                else:
                    assert float(values['nearest_m']) == distance
                return
        raise AssertionError((state, [m.message for m in messages]))

    try:
        expect(None, 'WAIT', 0.)
        expect(0.9, 'GO', 0.05)
        outputs = dict(preview.get_publisher_names_and_types_by_node(preview.get_name(), '/'))
        outputs.pop('/parameter_events', None)
        outputs.pop('/rosout', None)
        assert outputs == {'/mentorpi/preview/stop': ['diagnostic_msgs/msg/DiagnosticArray']}
        expect(0.18, 'NEAR', 0.)
        expect(0.60, 'HOLD', 0.)
        expect(0.9, 'GO', 0.05)
        expect(None, 'TIMEOUT', 0.)
        expect(0.9, 'GO', 0.05)
        expect(math.nan, 'UNKNOWN', 0.)
    finally:
        executor.shutdown()
        probe.destroy_node()
        preview.destroy_node()
        rclpy.try_shutdown()
