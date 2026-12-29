"""AMCL global localization in the simulated room. No initial map pose."""
import argparse
from collections import deque
import csv
import math
from pathlib import Path
import signal
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.msg import ParticleCloud
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster

from drift_model import align, interpolate, wrap

DRIVE_SECONDS = 18.
OUTPUT = Path(__file__).resolve().parents[1] / 'local_data' / 'amcl'


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def planar(pose):
    q = pose.orientation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    return pose.position.x, pose.position.y, yaw


class Localization(Node):
    def __init__(self, check):
        super().__init__('localization_experiment')
        self.command = self.create_publisher(Twist, '/sim/cmd_vel', 1)
        self.tf = TransformBroadcaster(self)
        self.reset = self.create_client(Empty, '/reinitialize_global_localization')
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for topic, msg, cb in [('/sim/odom', Odometry, self.on_odom),
                               ('/particle_cloud', ParticleCloud, self.on_cloud),
                               ('/amcl_pose', PoseWithCovarianceStamped, self.on_pose)]:
            self.create_subscription(msg, topic, cb, qos_profile_sensor_data)
        self.map_ready = False
        self.request = None
        self.history = deque(maxlen=400)
        self.start = None
        self.rows = []
        self.clouds = []
        self.done = False
        self.view = None
        if not check:
            from amcl_view import ParticleView
            self.view = ParticleView(self)

    def on_map(self, msg):
        self.map_ready = True

    def on_odom(self, msg):
        stamp = msg.header.stamp
        t = seconds(stamp)
        if self.history and t - self.history[-1][0] < .0299:
            return
        truth = planar(msg.pose.pose)
        if not self.history:
            self.origin = truth
        self.history.append((t, truth))
        # Express all motion relative to the starting car, never in the map frame.
        x, y, yaw = align(truth, self.origin, (0., 0., 0.))
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id, tf.child_frame_id = 'odom', 'base_link'
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation.z = math.sin(yaw/2)
        tf.transform.rotation.w = math.cos(yaw/2)
        self.tf.sendTransform(tf)

        if self.done:
            return
        if self.map_ready and self.request is None and self.reset.service_is_ready():
            self.request = self.reset.call_async(Empty.Request())
            self.get_logger().info('Global localization requested')
        if self.start is None:
            return
        elapsed = t - self.start
        cmd = Twist()
        if 0 <= elapsed < DRIVE_SECONDS:
            cmd.linear.x = .09
            cmd.angular.z = math.atan(.145 / 1.05)  # Gazebo steering angle in radians
        self.command.publish(cmd)
        if elapsed > DRIVE_SECONDS + 1.:
            self.report()

    def on_cloud(self, msg):
        if self.done or self.request is None or not self.history or not msg.particles:
            return
        t = self.history[-1][0]
        if self.start is None:
            self.start = t + 2.
        points = np.array([planar(p.pose) for p in msg.particles])
        self.clouds.append((t-self.start, points))
        if len(self.clouds) <= 3 or len(self.clouds) % 8 == 0:
            sx, sy = np.std(points[:, :2], axis=0)
            self.get_logger().info(f't={t-self.start:.1f} s, {len(points)} particles, '
                                   f'std x={sx:.3f} m, y={sy:.3f} m')
        if self.view:
            self.view.draw(points, self.rows, t-self.start)

    def on_pose(self, msg):
        if self.done or not self.history or self.start is None:
            return
        t = seconds(msg.header.stamp)
        if self.rows and t-self.start <= self.rows[-1][0]:
            return
        for i in range(len(self.history)-1, 0, -1):
            a, b = self.history[i-1], self.history[i]
            if a[0] <= t <= b[0] and b[0] - a[0] < .15:
                truth = interpolate(a[1], b[1], (t-a[0]) / (b[0]-a[0]))
                estimate = planar(msg.pose.pose)
                error = math.dist(truth[:2], estimate[:2])
                angle = abs(math.degrees(wrap(truth[2]-estimate[2])))
                self.rows.append((t-self.start, *truth, *estimate, error, angle))
                return

    def report(self):
        self.done = True
        if len(self.rows) < 10 or self.rows[-1][0] < DRIVE_SECONDS-1.5:
            raise RuntimeError(f'Incomplete /amcl_pose history: {len(self.rows)} samples')
        OUTPUT.mkdir(parents=True, exist_ok=True)
        with (OUTPUT / 'poses.csv').open('w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow('time,x,y,yaw,amcl_x,amcl_y,amcl_yaw,error_m,error_deg'.split(','))
            writer.writerows(self.rows)
        np.savez_compressed(OUTPUT / 'particles.npz',
                            times=[t for t, _ in self.clouds],
                            **{f'p{i}': p for i, (_, p) in enumerate(self.clouds)})
        data = np.array(self.rows)
        tail = data[data[:,0] >= DRIVE_SECONDS - 4]
        rms = np.sqrt(np.mean(tail[:,-2:]**2, axis=0))
        self.get_logger().info(f'{len(data)} samples. Last estimate: {100*data[-1,-2]:.2f} cm, '
                               f'{data[-1,-1]:.2f} deg. Last 4 s RMSE: '
                               f'{100*rms[0]:.2f} cm, {rms[1]:.2f} deg.')
        if len(tail) < 4 or not (rms[0] < .10 and rms[1] < 8):
            raise RuntimeError('AMCL did not converge')
        if self.view:
            self.view.draw(self.clouds[-1][1], self.rows, DRIVE_SECONDS)
        self.get_logger().info(f'PASS amcl: saved {OUTPUT}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = Localization(args.check)
    try:
        begin = time.monotonic()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.1)
            if node.done and args.check:
                break
            if node.request is not None and node.request.done() and node.request.exception():
                raise node.request.exception()
            if not node.done and time.monotonic()-begin > (20 if node.start is None else 80):
                raise RuntimeError('Timeout waiting for map, AMCL particles or odometry')
        if args.check and not node.done:
            raise RuntimeError('AMCL check interrupted')
    finally:
        node.command.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
