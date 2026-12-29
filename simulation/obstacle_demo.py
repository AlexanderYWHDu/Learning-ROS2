"""Gazebo obstacle experiment. Only the fixture knows where the box is."""
import csv
import math

import numpy as np
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from astar import inflate
from avoidance import Gate, STOP, distance, new_returns, project, temporary_mask
from hybrid import center, checked_plan
from pursuit import Path


class BoxFixture:
    """Spawn an unmodelled box. Optionally lift it after observing a full stop."""
    def __init__(self, node, mode):
        self.mode = mode
        self.spawn = node.create_client(SpawnEntity, '/spawn_entity')
        self.remove = node.create_client(DeleteEntity, '/delete_entity')
        self.request = None
        self.state = 'ABSENT'
        self.stopped = None
        self.min_gap = math.inf
        self.node = node

    def tick(self, elapsed, speed, world):
        if self.request is not None and self.request.done():
            result = self.request.result()
            if not result.success:
                raise RuntimeError(result.status_message)
            self.state = 'PRESENT' if self.state == 'ADDING' else 'REMOVED'
            self.request = None
            self.node.get_logger().info(f'BOX {self.state} at {elapsed:.2f}s')
        if self.state == 'ABSENT' and elapsed >= 3.:
            if not self.spawn.service_is_ready():
                raise RuntimeError('Gazebo factory unavailable')
            req = SpawnEntity.Request()
            req.name = 'temporary_carton'
            req.initial_pose.position.y = .20
            req.initial_pose.position.z = .12
            req.initial_pose.orientation.w = 1.
            req.xml = """<sdf version="1.6"><model name="temporary_carton">
            <static>true</static><link name="carton">
            <collision name="box"><geometry><box><size>.18 .20 .24</size></box></geometry></collision>
            <visual name="box"><geometry><box><size>.18 .20 .24</size></box></geometry></visual>
            </link></model></sdf>"""
            self.request = self.spawn.call_async(req)
            self.state = 'ADDING'
        if self.state in ('PRESENT', 'REMOVING'):
            # Evaluation only. A 14 cm disc bounds the simulated car.
            gap = math.hypot(max(abs(world.x)-.09, 0.), max(abs(world.y-.2)-.10, 0.))-.14
            self.min_gap = min(self.min_gap, gap)
            if speed >= .01:
                self.stopped = None
            elif self.stopped is None:
                self.stopped = elapsed
            elif self.mode == 'temporary' and elapsed-self.stopped >= 2. and self.state == 'PRESENT':
                req = DeleteEntity.Request()
                req.name = 'temporary_carton'
                self.request = self.remove.call_async(req)
                self.state = 'REMOVING'


class ObstacleDemo:
    def __init__(self, node, mode):
        self.node = node
        self.fixture = BoxFixture(node, mode)
        self.known = inflate(node.grid.free, node.grid.resolution, .065)
        self.scan = None
        self.gate = Gate()
        self.status = 'NO SCAN'
        self.returns = np.empty((0, 2))
        self.original = []
        self.events = []
        self.detours = 0
        self.still = 0.
        self.resumed = self.slowed = False
        node.create_subscription(LaserScan, '/sim/scan', self.receive, qos_profile_sensor_data)

    def receive(self, msg):
        self.scan = msg

    def sense(self, pose, path, reference):
        if self.scan is None:
            return
        scan, self.scan = self.scan, None
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec*1e-9
        points = project(scan, pose)
        if points is None:
            self.gate.invalidate()
            self.returns = np.empty((0, 2))
            return
        self.returns = new_returns(self.node.grid, self.known, points)
        start = path.arc.searchsorted(path.progress)
        end = path.arc.searchsorted(path.progress+.95, side='right')
        future = np.asarray([p[:2] for p in reference[start:end:2]]).reshape(-1, 2)
        self.gate.update(stamp, distance(points, pose, future))

    def detour(self, pose):
        node = self.node
        dynamic = temporary_mask(node.grid, self.returns, pose)
        route = checked_plan(node.grid, node.blocked | dynamic, pose, node.target)
        path = Path(points=[sample.rear[:2] for sample in route.samples])
        self.original = node.reference
        node.reference = [center(sample.rear) for sample in route.samples]
        node.path = path
        self.detours += 1
        self.gate = Gate()  # Verify the new corridor with fresh scans before moving.
        node.get_logger().info(f'DETOUR {path.total:.2f}m from {len(self.returns)} lidar points')

    def limit(self, t, speed):
        n = self.node
        elapsed = t-n.started
        self.fixture.tick(elapsed, speed, n.world)
        self.sense(n.pose, n.path, n.reference)
        state, cap = self.gate.tick(t, speed)
        nearest = self.gate.nearest
        if self.gate.still_since is not None:
            self.still = max(self.still, t-self.gate.still_since)
        if state == 'REPLAN':
            if self.detours:
                state = 'BLOCKED'
            else:
                try:
                    self.detour(n.pose)
                except ValueError as exc:
                    n.get_logger().warning(str(exc))
                    self.gate.still_since = t
                    state = 'BLOCKED'
        if state == 'SLOW' and speed > .02:
            self.slowed = True
        if self.still > .5 and speed > .02 and cap > 0.:
            self.resumed = True
        self.events.append((elapsed, state, nearest, cap, speed, self.detours))
        if state != self.status:
            n.get_logger().info(f'{elapsed:.2f}s {state} speed={speed:.3f} nearest={nearest}')
        self.status = state
        return cap

    def report(self, output):
        with (output/'obstacle.csv').open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['time', 'state', 'nearest_m', 'limit_mps', 'speed_mps', 'replans'])
            w.writerows(self.events)
        box = self.fixture
        summary = (f'{box.mode}: stopped={self.still:.2f}s detours={self.detours} '
                   f'resumed={self.resumed} min_disc_gap={box.min_gap:.3f}m')
        self.node.get_logger().info(summary)
        correct = ((self.detours == 0 and box.state == 'REMOVED') if box.mode == 'temporary'
                   else (self.detours == 1 and box.state == 'PRESENT'))
        if self.node.check and not (self.slowed and self.still >= 1. and self.resumed
                                    and correct and 0 < box.min_gap < STOP):
            raise RuntimeError('Obstacle experiment incomplete: ' + summary)
