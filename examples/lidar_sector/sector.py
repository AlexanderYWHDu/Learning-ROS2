"""在雷达坐标系中找出前方扇区内最近的有效回波。"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import MarkerArray

from view import make_markers


def nearest_in_sector(scan, center, half_width):
    """角度单位为弧度。返回 (距离, 雷达角度)，没有有效回波时返回 None。"""
    nearest = None
    for i, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
            continue
        angle = scan.angle_min + i * scan.angle_increment
        # 将方向差折回 [-π, π]，例如 359° 相对 0° 是 -1°。
        offset = math.remainder(angle - center, math.tau)
        if abs(offset) <= half_width + 1e-6:
            if nearest is None or distance < nearest[0]:
                nearest = (distance, math.remainder(angle, math.tau))
    return nearest


class SectorReader(Node):
    def __init__(self, topic='/scan_raw'):
        super().__init__('sector_reader')
        self.center = math.radians(self.declare_parameter('center_deg', 0.0).value)
        self.half_width = math.radians(self.declare_parameter('half_deg', 30.0).value)
        self.threshold = self.declare_parameter('threshold_m', 0.5).value
        if not (math.isfinite(self.center) and 0 < self.half_width <= math.pi
                and 0 < self.threshold < math.inf):
            raise ValueError('Check center_deg, half_deg (0, 180] and threshold_m > 0')
        self.display = self.create_publisher(MarkerArray, '/lesson/sector', 5)
        self.create_subscription(LaserScan, topic, self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f'Waiting for {topic}')

    def on_scan(self, scan):
        hit = nearest_in_sector(scan, self.center, self.half_width)
        if hit is None:
            label = 'UNKNOWN | no valid return'
        else:
            distance, angle = hit
            state = 'NEAR' if distance <= self.threshold else 'FAR'
            label = f'{state} | {distance:.2f} m | {math.degrees(angle):+.1f} deg'

        self.get_logger().info(label, throttle_duration_sec=0.5)
        self.display.publish(make_markers(
            scan, self.center, self.half_width, self.threshold, hit, label
        ))


def main():
    rclpy.init()
    node = SectorReader()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
