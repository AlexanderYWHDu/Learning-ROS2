"""监听本地雷达，输出仅供观察。没有车端通信和底盘发布接口。"""
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker

from model import compute
from stop_logic import StopLogic


class StopPreview(Node):
    def __init__(self):
        super().__init__('stop_preview')
        self.logic = StopLogic()
        self.previous = None
        self.velocity = self.create_publisher(Twist, '/lesson/stop_preview', 1)
        self.status = self.create_publisher(Marker, '/lesson/stop_status', 1)
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)

    def on_scan(self, scan):
        self.logic.update(scan, time.monotonic(), time.time())

    def tick(self):
        state, target = self.logic.output(time.monotonic(), time.time())
        motion = compute(target, 0.0)
        msg = Twist()
        msg.linear.x = motion.speed
        self.velocity.publish(msg)
        label = f'PREVIEW  {state}  {motion.speed:.2f} m/s'
        if state != self.previous:
            self.get_logger().info(label)
            self.previous = state

        marker = Marker()
        marker.header.frame_id = 'lidar_frame'
        marker.ns = 'stop_preview'
        marker.type = Marker.TEXT_VIEW_FACING
        marker.text = label
        marker.scale.z = 0.09
        marker.pose.orientation.w = 1.0
        marker.pose.position.y = 1.10
        marker.pose.position.z = 0.1
        marker.color.a = 1.0
        marker.color.r, marker.color.g, marker.color.b = (
            (0.3, 0.95, 0.8) if state == 'GO' else (1.0, 0.72, 0.27))
        marker.lifetime.nanosec = 200000000
        self.status.publish(marker)


if __name__ == '__main__':
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init()
    node = StopPreview()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
