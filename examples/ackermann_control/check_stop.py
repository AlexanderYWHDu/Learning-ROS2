"""本地 ROS 集成测试。发送合成扫描，检查预览状态和实际收到的 Twist。"""
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker


def main():
    os.environ.update(ROS_DOMAIN_ID='82', ROS_LOCALHOST_ONLY='1')
    rclpy.init(args=[])
    node = rclpy.create_node('stop_test')
    source = node.create_publisher(LaserScan, '/scan_raw', 1)
    speeds, states = [], []
    node.create_subscription(Twist, '/lesson/stop_preview', lambda m: speeds.append(m.linear.x), 1)
    node.create_subscription(Marker, '/lesson/stop_status', lambda m: states.append(m.text), 1)
    child = subprocess.Popen([sys.executable, str(Path(__file__).with_name('stop_preview.py'))])
    scan = LaserScan()
    scan.header.frame_id = 'lidar_frame'
    scan.angle_increment = math.tau / 400
    scan.angle_max = scan.angle_increment * 399
    scan.range_min, scan.range_max = 0.1, 10.0

    def phase(distance, reason, speed, duration=0.7):
        speeds.clear()
        states.clear()
        end = time.monotonic() + duration
        next_scan = 0
        while time.monotonic() < end:
            if distance is not None and time.monotonic() >= next_scan:
                scan.header.stamp = node.get_clock().now().to_msg()
                scan.ranges = [distance] * 400
                source.publish(scan)
                next_scan = time.monotonic() + 0.1
            rclpy.spin_once(node, timeout_sec=0.01)
        assert len(speeds) >= 3 and speeds[-3:] == [speed] * 3, speeds
        assert states and reason in states[-1], states
        print('PASS', distance, states[-1])

    try:
        phase(None, 'WAIT', 0.0, 1.6)
        phase(0.9, 'GO', 0.05)
        phase(0.18, 'NEAR', 0.0)
        phase(0.60, 'HOLD', 0.0)
        phase(0.9, 'GO', 0.05)
        phase(None, 'TIMEOUT', 0.0)
        phase(0.9, 'GO', 0.05)
        phase(math.nan, 'UNKNOWN', 0.0)
    finally:
        child.terminate()
        child.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
