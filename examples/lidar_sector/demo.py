"""离线演示。只在专用话题发布合成扫描，不向 /scan_raw 写入数据。"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import LaserScan

from sector import SectorReader


def main():
    rclpy.init()
    topic = '/lesson/demo_scan'
    node = SectorReader(topic)
    publisher = node.create_publisher(LaserScan, topic, 5)
    start = time.monotonic()

    def publish():
        # 纸箱前表面在 0.30 至 0.90 米之间往返。旁边放一个更近的干扰物。
        box_x = 0.60 + 0.30 * math.cos((time.monotonic() - start) * math.pi / 4)
        scan = LaserScan()
        scan.header.frame_id = 'lidar_frame'
        scan.header.stamp = node.get_clock().now().to_msg()
        scan.angle_increment = math.tau / 400
        scan.angle_max = 399 * scan.angle_increment
        scan.range_min, scan.range_max = 0.1, 10.0
        ranges = []
        for i in range(400):
            angle = i * scan.angle_increment
            x, y = math.cos(angle), math.sin(angle)
            if x > 0 and abs(box_x * y) <= 0.16 * x:
                distance = box_x / x
            elif y > 0 and abs(x) < 0.3 * y:
                distance = 0.22 / y
            else:
                distance = 1.4 / max(abs(x), abs(y))
            ranges.append(distance)
        scan.ranges = ranges
        publisher.publish(scan)

    node.create_timer(0.1, publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
