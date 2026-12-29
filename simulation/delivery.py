"""Gazebo only. Hybrid A* to a map pose, then rear-axle Pure Pursuit."""
import argparse
import csv
import math
import signal
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

from astar import DATA, GOAL, RADIUS, Grid, inflate
from hybrid import Pose, center, checked_plan, wrap
from pursuit import Path, rear_axle, steering

LOOKAHEAD = .14
POSITION_TOL = .04
YAW_TOL = math.radians(8)


def planar(pose):
    q = pose.orientation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    return Pose(pose.position.x, pose.position.y, yaw)


def errors(pose, goal):
    return math.dist(pose[:2], goal[:2]), abs(wrap(pose.yaw-goal.yaw))


class Delivery(Node):
    def __init__(self, grid, goal, check, amcl=False, obstacle=None):
        super().__init__('delivery')
        self.grid = grid
        self.blocked = inflate(grid.free, grid.resolution, RADIUS)
        self.guard = inflate(grid.free, grid.resolution, .14)
        self.check = check
        self.output = DATA / ('delivery_amcl' if amcl else 'delivery')
        self.obstacle = None
        if obstacle:
            from obstacle_demo import ObstacleDemo
            self.output = DATA / 'avoid' / obstacle
            self.obstacle = ObstacleDemo(self, obstacle)
        self.localizer = None
        self.wait_since = None
        self.evaluation = []
        if amcl:
            from delivery_amcl import Localizer
            self.localizer = Localizer(self, planar)
        self.cmd = self.create_publisher(Twist, '/sim/cmd_vel', 1)
        self.create_subscription(Odometry, '/sim/odom', self.observe, qos_profile_sensor_data)
        self.view = None
        if not check:
            from delivery_view import DeliveryView
            self.view = DeliveryView(self)
            if not obstacle:
                self.create_subscription(PoseStamped, '/lesson/goal', self.select, 1)
        self.pending = goal
        self.state = 'LOCALIZING' if amcl else 'READY'
        self.pose = self.target = self.path = self.ahead = None
        self.rows = []
        self.reference = []
        self.previous = self.redraw = -1.
        self.last_received = time.monotonic()

    def select(self, msg):
        if msg.header.frame_id != 'map' or self.state in ('DRIVING', 'STOPPING'):
            self.get_logger().warning('Wait for a stop and select a goal in map')
            return
        self.pending = planar(msg.pose)

    def begin(self, t):
        goal, self.pending = self.pending, None
        self.cmd.publish(Twist())
        self.target = self.path = self.ahead = None
        self.rows, self.reference = [], []
        self.evaluation = []
        try:
            route = checked_plan(self.grid, self.blocked, self.pose, goal)
            if len(route.samples) < 2:
                raise ValueError('Choose a different destination')
            # Each sample already contains the rear-axle position.
            self.path = Path(points=[s.rear[:2] for s in route.samples])
        except ValueError as exc:
            if self.check:
                raise
            self.get_logger().warning(str(exc))
            self.state = 'NO ROUTE'
            return
        self.target = goal
        self.reference = [center(s.rear) for s in route.samples]
        self.started, self.settled = t, None
        self.timeout = self.path.total/.035 + (25 if self.obstacle else 6)
        self.state = 'DRIVING'
        self.get_logger().info(f'PLAN rear={self.path.total:.3f}m, goal={goal}')

    def observe(self, msg):
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec*1e-9
        if t - self.previous < .0499:
            return
        self.previous, self.last_received = t, time.monotonic()
        self.world = planar(msg.pose.pose)
        if self.localizer:
            estimate = self.localizer.update(t, stamp, self.world)
            if estimate is None:
                self.cmd.publish(Twist())
                if self.state in ('DRIVING', 'STOPPING'):
                    self.finish('LOST POSE')
                if self.wait_since is None:
                    self.wait_since = t
                if self.check and t-self.wait_since > 20.:
                    raise RuntimeError('No fresh AMCL lock within 20 simulated seconds')
                if self.state != 'LOCALIZING':
                    self.get_logger().warning('AMCL feedback stale. Stopped, waiting for fresh fixes.')
                self.state = 'LOCALIZING'
                if self.view and t-self.redraw >= .2:
                    self.view.draw(self)
                    self.redraw = t
                return
            self.wait_since = None
            self.pose = Pose(*estimate)
            if self.state == 'LOCALIZING':
                self.state = 'READY'
                self.target = self.path = self.ahead = None
                self.rows, self.reference, self.evaluation = [], [], []
                self.get_logger().info(f'AMCL ready: {self.pose}')
        else:
            self.pose = self.world
        v = msg.twist.twist.linear
        speed = math.hypot(v.x, v.y)
        if self.pending is not None and speed < .01:
            self.begin(t)
        if self.state in ('DRIVING', 'STOPPING'):
            if self.localizer:
                d, a = errors(self.pose, self.world)
                self.evaluation.append((t-self.started, *self.world, *self.pose, d,
                                        math.degrees(a), self.localizer.fusion.count))
            self.follow(t, speed)
        if self.view and t-self.redraw >= .099:
            self.view.draw(self)
            self.redraw = t

    def follow(self, t, speed):
        cap = self.obstacle.limit(t, speed) if self.obstacle else .09
        rear = rear_axle(*self.pose)
        self.ahead, error = self.path.update(rear, lookahead=LOOKAHEAD)
        remaining = self.path.total - self.path.progress
        x, y = self.grid.cell(self.pose[:2])
        inside = 0 <= y < self.guard.shape[0] and 0 <= x < self.guard.shape[1]
        elapsed = t-self.started
        cmd = Twist()
        if not inside or self.guard[y, x] or error > .08 or elapsed > self.timeout:
            self.cmd.publish(cmd)
            self.finish('ABORTED')
            return
        if remaining < .009:
            self.state = 'STOPPING'
        if self.state == 'DRIVING' and cap > 0.:
            cmd.linear.x = min(cap, max(.04, .7*remaining))
            # The Gazebo Ackermann plugin expects a steering angle in radians.
            cmd.angular.z = steering(rear, self.pose.yaw, self.ahead)
        self.cmd.publish(cmd)
        self.rows.append((elapsed, *self.pose, *rear, *self.ahead, self.path.progress,
                          error, cmd.linear.x, cmd.angular.z, speed))
        if self.state == 'STOPPING':
            if speed >= .01:
                self.settled = None
            elif self.settled is None:
                self.settled = t
            elif t-self.settled >= .5:
                distance, angle = errors(self.pose, self.target)
                ok = distance <= POSITION_TOL and angle <= YAW_TOL
                self.finish('ARRIVED' if ok else 'OFF TARGET')

    def finish(self, status):
        self.state = status
        self.ahead = None
        self.cmd.publish(Twist())
        self.output.mkdir(parents=True, exist_ok=True)
        with (self.output/'tracking.csv').open('w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow('t,x,y,yaw,rear_x,rear_y,ahead_x,ahead_y,progress,error,v_cmd,steer,speed'.split(','))
            writer.writerows(self.rows)
        with (self.output/'plan.csv').open('w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['x', 'y', 'yaw', 'rear_x', 'rear_y'])
            writer.writerows((*p, *r) for p, r in zip(self.reference, self.path.points))
        d, a = errors(self.pose, self.target)
        peak = max((row[9] for row in self.rows), default=0.)
        result = (f'{status} time={self.previous-self.started:.1f}s position={100*d:.2f}cm '
                  f'yaw={math.degrees(a):.2f}deg max_tracking={100*peak:.2f}cm')
        if self.localizer:
            with (self.output/'evaluation.csv').open('w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow('t,true_x,true_y,true_yaw,x,y,yaw,error_m,error_deg,fix_count'.split(','))
                writer.writerows(self.evaluation)
            true_d, true_a = errors(self.world, self.target)
            rms = np.sqrt(np.mean(np.square(np.asarray(self.evaluation)[:, 7:9]), axis=0))
            result += (f' actual={true_d*100:.2f}cm/{math.degrees(true_a):.2f}deg '
                       f'localization_rms={rms[0]*100:.2f}cm/{rms[1]:.2f}deg')
            if self.obstacle:
                self.obstacle.report(self.output)
            if self.check and status == 'ARRIVED' and (true_d > POSITION_TOL or true_a > YAW_TOL):
                raise RuntimeError('Missed ground truth tolerance: ' + result)
        if self.check and status != 'ARRIVED':
            raise RuntimeError(result)
        self.get_logger().info(result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goal', nargs=3, type=float, metavar=('X', 'Y', 'DEG'))
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--amcl', action='store_true')
    parser.add_argument('--obstacle', choices=['temporary', 'persistent'])
    args = parser.parse_args()
    goal = Pose(*GOAL, 0.) if args.check or args.obstacle else None
    if args.goal:
        x, y, deg = args.goal
        if not all(map(math.isfinite, args.goal)):
            parser.error('Expected finite coordinates and heading')
        goal = Pose(x, y, wrap(math.radians(deg)))
    try:
        grid = Grid.load(DATA/'maps'/'room.yaml')
    except FileNotFoundError:
        parser.error('First run: bash simulation/run.sh slam --check')
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    node = Delivery(grid, goal, args.check, args.amcl, args.obstacle)
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
            if args.check and node.state == 'ARRIVED':
                break
            if time.monotonic()-node.last_received > 5:
                raise RuntimeError('Lost /sim/odom')
        if args.check and node.state != 'ARRIVED':
            raise RuntimeError('Test interrupted')
    finally:
        if rclpy.ok():
            node.cmd.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
