"""Track a path in Gazebo Classic. No hardware bridge or real vehicle topics."""
import argparse
import csv
import math
import signal
import time
from pathlib import Path as Directory

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

from pursuit import Path, RADIUS, WHEELBASE, fitted_radius, rear_axle, steering


class Tracker(Node):
    def __init__(self, course, check):
        super().__init__('path_tracker')
        self.course = course
        self.path = Path(course)
        self.mapper = None
        self.drift = None
        if course == 'drift':
            from drift import DriftExperiment
            self.drift = DriftExperiment(self, check)
        if course == 'slam':
            from mapping import MapRecorder
            self.mapper = MapRecorder(self)
        self.command = self.create_publisher(Twist, '/sim/cmd_vel', 1)
        self.create_subscription(Odometry, '/sim/odom', self.observe, qos_profile_sensor_data)
        self.view = None
        if not check and self.drift is None:
            from track_view import TrackView
            self.view = TrackView(self, self.path, mapping=self.mapper is not None)
        self.start = self.previous_t = self.previous_yaw = None
        self.last_received = time.monotonic()
        self.turn = 0.0
        self.finished = self.settling = None
        self.rows = []
        self.passed = False

    def observe(self, msg):
        if self.passed and not self.drift:
            return
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        if self.previous_t is not None and t - self.previous_t < 0.0499:
            return
        self.last_received = time.monotonic()
        self.previous_t = t
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        if self.drift:
            self.drift.observe(stamp, t, (pose.position.x, pose.position.y, yaw))
            if self.passed:
                return
        rear = rear_axle(pose.position.x, pose.position.y, yaw)
        if self.start is None:
            self.start = t
            self.previous_yaw = yaw
        self.turn += math.remainder(yaw - self.previous_yaw, math.tau)
        self.previous_yaw = yaw
        goal, error = self.path.update(rear)
        fixed = self.course == 'fixed'
        if fixed:
            # Open loop: odometry decides when to stop, never the steering command.
            delta = math.atan(WHEELBASE / RADIUS)
            done = self.turn >= math.tau
        else:
            delta = steering(rear, yaw, goal)
            done = self.path.finished(rear)
        if done and self.finished is None:
            self.finished = t
        if t - self.start > self.path.total / 0.035 + 5 or error > 0.35:
            raise RuntimeError(f'Off course or timed out: error={error:.3f} m')
        cmd = Twist()
        if self.finished is None:
            cmd.linear.x = 0.09
            # This Gazebo plugin reads a steering angle, not a yaw rate.
            cmd.angular.z = delta
            self.rows.append((t-self.start, *rear, yaw, *goal, delta, error, self.path.progress))
        self.command.publish(cmd)
        if self.view and (len(self.rows) % 3 == 0 or self.finished is not None):
            self.view.draw(self.rows, rear, yaw, goal, error, self.finished is not None)
        if self.finished is None:
            return
        velocity = msg.twist.twist.linear
        if math.hypot(velocity.x, velocity.y) >= 0.01:
            self.settling = None
        elif self.settling is None:
            self.settling = t
        elif t - self.settling > 0.5:
            self.report(rear)

    def report(self, rear):
        data = np.array(self.rows)
        errors = data[:, 7]
        rms = math.sqrt(np.mean(errors**2))
        peak = errors.max()
        end = np.linalg.norm(rear - self.path.points[-1])
        folder = Directory(__file__).resolve().parents[1] / 'local_data' / 'tracking'
        folder.mkdir(parents=True, exist_ok=True)
        with (folder / (self.course + '.csv')).open('w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow('t,x,y,yaw,goal_x,goal_y,steer,error,progress'.split(','))
            writer.writerows(self.rows)
        extra = ''
        if self.course in ('circle', 'fixed'):
            radius = fitted_radius(data[:, 1:3])
            extra = f' fit_radius={radius:.4f}m turn={math.degrees(self.turn):.1f}deg'
        if self.course == 'fixed':
            ok = abs(radius - RADIUS) < 0.15 and self.turn >= math.tau
        else:
            ok = rms < 0.035 and peak < 0.08 and end < 0.04
        result = (f'{self.course}: time={data[-1,0]:.1f}s RMS={rms*1000:.1f}mm '
                  f'max={peak*1000:.1f}mm end={end*1000:.1f}mm{extra}')
        if not ok:
            raise RuntimeError(result)
        self.get_logger().info(('PASS path tracking ' if self.drift else 'PASS ') + result)
        if self.mapper:
            self.mapper.save()
        if self.drift:
            self.drift.report(self.start, self.finished)
        self.passed = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('course', choices=['fixed', 'circle', 's', 'eight', 'slam', 'drift'])
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = Tracker(args.course, args.check)
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.passed and args.check:
                break
            if not node.passed and time.monotonic() - node.last_received > 4.0:
                raise RuntimeError('Lost /sim/odom')
        if args.check and not node.passed:
            raise RuntimeError('Test interrupted')
    finally:
        if rclpy.ok():
            node.command.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
