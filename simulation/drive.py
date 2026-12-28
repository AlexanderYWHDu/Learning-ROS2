"""Gazebo-only straight approach. Check stopping against the simulated vehicle pose."""
import argparse
import math
import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import MarkerArray

from sector import nearest_in_sector
from stop_logic import STOP, StopLogic, front_distance
from view import make_markers


class Approach(Node):
    def __init__(self):
        super().__init__('parcel_approach')
        self.logic = StopLogic()
        self.cmd = self.create_publisher(Twist, '/sim/cmd_vel', 1)
        self.markers = self.create_publisher(MarkerArray, '/lesson/sector', 1)
        self.create_subscription(LaserScan, '/sim/scan', self.scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/sim/odom', self.odom, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.start = None
        self.nearest = None
        self.position = None
        self.last_pose = None
        self.previous = None
        self.stopped_at = None
        self.passed = False

    def sim_time(self):
        return self.get_clock().now().nanoseconds / 1e9

    def scan(self, msg):
        self.nearest = front_distance(msg)
        self.logic.update(msg, time.monotonic(), self.sim_time())
        hit = nearest_in_sector(msg, 0.0, math.pi / 6)
        distance = '---' if self.nearest is None else f'{self.nearest:.2f} m'
        label = f'SIM  {self.logic.state}  |  {distance}'
        self.markers.publish(make_markers(msg, 0.0, math.pi / 6, STOP, hit, label))

    def odom(self, msg):
        p = msg.pose.pose.position
        self.position = (p.x, p.y)
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.last_pose = time.monotonic()

    def tick(self):
        now = time.monotonic()
        state, speed = self.logic.output(now, self.sim_time())
        if self.position is None or now - self.last_pose > 0.30:
            state, speed = 'NO ODOM', 0.0
        if speed and self.start is None:
            self.start = self.position
        cmd = Twist()
        # Gazebo's Ackermann plugin takes a steering angle in angular.z. Straight only.
        cmd.linear.x = speed
        self.cmd.publish(cmd)
        if state != self.previous:
            self.get_logger().info(f'{state}  target={speed:.2f} m/s  range={self.nearest}')
            self.previous = state
        if self.start is None or self.position is None:
            return
        dx, dy = (a - b for a, b in zip(self.position, self.start))
        if state == 'NEAR' and self.speed < 0.01 and self.nearest is not None:
            if self.stopped_at is None:
                self.stopped_at = self.sim_time()
            if self.sim_time() - self.stopped_at >= 1.0 and not self.passed:
                if 0.34 < dx < 0.46 and abs(dy) < 0.05 and 0.45 < self.nearest <= 0.50:
                    self.passed = True
                    self.get_logger().info(
                        f'PASS  dx={dx:.3f} m  dy={dy:.3f} m  '
                        f'range={self.nearest:.3f} m  speed={self.speed:.4f} m/s')
        else:
            self.stopped_at = None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    rclpy.init(args=['drive', '--ros-args', '-p', 'use_sim_time:=true'],
               signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = Approach()
    deadline = time.monotonic() + 45
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
            if args.check and node.passed:
                break
            if args.check and time.monotonic() >= deadline:
                raise RuntimeError(f'Stop not verified: pose={node.position}, range={node.nearest}')
        if args.check and not node.passed:
            raise RuntimeError('Check interrupted before the vehicle stopped')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.cmd.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
