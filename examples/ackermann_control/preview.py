"""仅在本机预览 Twist。模拟短时输入，随后中断输入并观察输出归零。"""
import argparse
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from model import TIMEOUT, compute


class Preview(Node):
    def __init__(self, speed, steer_deg):
        super().__init__('ackermann_preview')
        self.output = self.create_publisher(Twist, '/lesson/ackermann/preview', 1)
        self.speed, self.steer_deg = speed, steer_deg
        self.start = time.monotonic()
        self.last_input = None
        self.previous_state = None
        self.done = False
        # 两个独立的定时回调，输入停止后输出仍继续运行。
        self.source = self.create_timer(0.10, self.receive_target)
        self.create_timer(0.05, self.tick)

    def receive_target(self):
        if time.monotonic() - self.start >= 1.5:
            self.source.cancel()
        else:
            self.last_input = time.monotonic()

    def tick(self):
        now = time.monotonic()
        age = float('inf') if self.last_input is None else now - self.last_input
        motion = compute(self.speed, self.steer_deg, age)
        msg = Twist()
        msg.linear.x = motion.speed
        msg.angular.z = motion.yaw_rate
        self.output.publish(msg)

        state = 'WAIT' if self.last_input is None else ('TIMEOUT' if age >= TIMEOUT else 'INPUT')
        if state != self.previous_state:
            self.get_logger().info(
                f'{state}  v={motion.speed:+.3f} m/s  steer={motion.steer_deg:+.1f} deg  '
                f'w={motion.yaw_rate:+.3f} rad/s  '
                f'L={motion.left:+.3f} R={motion.right:+.3f} m/s')
            self.previous_state = state
        if state == 'TIMEOUT' and age >= TIMEOUT + 0.5:
            self.done = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed', type=float, default=0.10)
    parser.add_argument('--steer-deg', type=float, default=20.0)
    args = parser.parse_args()
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init(args=[])
    node = Preview(args.speed, args.steer_deg)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
