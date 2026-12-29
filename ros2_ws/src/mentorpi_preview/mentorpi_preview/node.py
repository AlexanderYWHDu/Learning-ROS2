"""Subscribe to scans and publish diagnostics only. There is no motor interface."""
import signal
import time
from threading import Event

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

from .stop_logic import StopLogic


class StopPreview(Node):
    def __init__(self):
        super().__init__('mentorpi_stop_preview')
        self.logic = StopLogic()
        self.previous = None
        self.report = self.create_publisher(DiagnosticArray, '/mentorpi/preview/stop', 1)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        # 即使暂停 rosbag 或 Gazebo，断流检测也必须继续运行。
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'Preview only | {self.resolve_topic_name("scan")}')

    def on_scan(self, scan):
        ros_time = self.get_clock().now().nanoseconds / 1e9
        if self.get_clock().ros_time_is_active and ros_time == 0:
            self.logic.hold('WAIT')
            return
        self.logic.update(scan, time.monotonic(), ros_time)

    def tick(self):
        stamp = self.get_clock().now()
        state, speed = self.logic.output(time.monotonic(), stamp.nanoseconds / 1e9)
        distance = self.logic.distance
        distance_text = 'unknown' if distance is None else f'{distance:.3f}'
        status = DiagnosticStatus()
        status.name = 'mentorpi/straight_stop_preview'
        status.hardware_id = 'lidar_frame'
        status.level = DiagnosticStatus.OK if state == 'GO' else DiagnosticStatus.WARN
        status.message = state
        status.values = [
            KeyValue(key='nearest_m', value=distance_text),
            KeyValue(key='preview_mps', value=f'{speed:.2f}'),
        ]
        msg = DiagnosticArray()
        msg.header.stamp = stamp.to_msg()
        msg.status = [status]
        self.report.publish(msg)
        if self.previous != state:
            self.previous = state
            self.get_logger().info(f'{state} | nearest_m={distance_text} | preview_mps={speed:.2f}')


def main(args=None):
    # launch 和终端可能各发一次 SIGINT。只设置退出标志，避免打断资源清理。
    stop = Event()
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    node = StopPreview()
    try:
        while not stop.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
