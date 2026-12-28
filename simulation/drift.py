"""Inject biased TF into SLAM only. Compare base_link poses at SLAM scan times."""
import csv
from collections import deque
import math
from pathlib import Path

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from tf2_ros import TransformBroadcaster
from rclpy.qos import qos_profile_sensor_data

from drift_model import advance, align, interpolate, wrap


class DriftExperiment:
    def __init__(self, node, check):
        self.log = node.get_logger()
        self.tf = TransformBroadcaster(node)
        self.history = deque(maxlen=200)
        self.samples = []
        self.done = False
        self.view = None
        if not check:
            from drift_view import DriftView
            self.view = DriftView(node)
        node.create_subscription(PoseWithCovarianceStamped, '/pose', self.corrected,
                                 qos_profile_sensor_data)

    def observe(self, stamp, t, truth):
        if self.history:
            _, previous, estimate = self.history[-1]
            estimate = advance(previous, truth, estimate)
        else:
            estimate = truth
        self.history.append((t, truth, estimate))

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x, tf.transform.translation.y = estimate[:2]
        tf.transform.translation.z = .0335
        tf.transform.rotation.z = math.sin(estimate[2] / 2)
        tf.transform.rotation.w = math.cos(estimate[2] / 2)
        self.tf.sendTransform(tf)

    def corrected(self, msg):
        if self.done or msg.header.frame_id != 'map':
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.samples and t <= self.samples[-1][0]:
            return
        # Skip uncovered times rather than treating the latest truth as simultaneous.
        for i in range(len(self.history)-1, 0, -1):
            a, b = self.history[i-1], self.history[i]
            if a[0] <= t <= b[0] and b[0] - a[0] < .15:
                u = (t-a[0]) / (b[0]-a[0])
                truth = interpolate(a[1], b[1], u)
                odom = interpolate(a[2], b[2], u)
                break
        else:
            return
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        slam = (pose.position.x, pose.position.y, yaw)
        if not self.samples:
            self.origin, self.target = truth, slam
            self.log.info(f'First SLAM scan at {t:.2f}s, truth={truth}, slam={slam}')
        truth = align(truth, self.origin, self.target)
        odom = align(odom, self.origin, self.target)
        row = (t, *truth, *odom, *slam, math.dist(truth[:2], odom[:2]),
               math.dist(truth[:2], slam[:2]), wrap(odom[2]-truth[2]), wrap(slam[2]-truth[2]))
        self.samples.append(row)
        if self.view:
            self.view.draw(self.samples)

    def report(self, start, finish):
        self.done = True
        if len(self.samples) < 50:
            raise RuntimeError(f'Only {len(self.samples)} matches. Check /pose, /tf and /sim/scan.')
        data = np.array(self.samples)
        data[:, 0] -= start
        if (data[0, 0] > 2 or data[-1, 0] < finish-start-2 or
                np.diff(data[:, 0]).max() > 2 or not np.isfinite(data).all()):
            raise RuntimeError('Incomplete synchronized lap')
        folder = Path(__file__).resolve().parents[1] / 'local_data' / 'drift'
        folder.mkdir(parents=True, exist_ok=True)
        with (folder / 'poses.csv').open('w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow('t,truth_x,truth_y,truth_yaw,odom_x,odom_y,odom_yaw,slam_x,slam_y,slam_yaw,odom_m,slam_m,odom_rad,slam_rad'.split(','))
            writer.writerows(data)
        rms = np.sqrt(np.mean(data[:, 10:]**2, axis=0))
        self.log.info(f'{len(data)} matches from {data[0,0]:.2f} to {data[-1,0]:.2f}s')
        for i, name in enumerate(('Odometry', 'SLAM')):
            self.log.info(f'{name}: position RMSE={100*rms[i]:.2f} cm, '
                          f'last={100*data[-1,10+i]:.2f} cm, yaw RMSE={math.degrees(rms[i+2]):.2f} deg')
        if rms[0] < .05 or rms[1] >= rms[0] or rms[3] >= rms[2]:
            raise RuntimeError('Expected drift and improved position and heading estimates')
        self.log.info(f'PASS drift: saved {folder}/poses.csv')
