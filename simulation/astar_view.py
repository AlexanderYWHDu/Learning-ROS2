"""Display grid planning only. No vehicle commands and no dependency on Gazebo."""
import math
from pathlib import Path as FilePath
import signal
import subprocess

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from visualization_msgs.msg import Marker, MarkerArray

from astar import astar, save_path


class Planner(Node):
    name = 'astar_lesson'
    topic = '/lesson/astar_path'
    labels = ('A* route', 'Point robot')

    def __init__(self, grid, blocked, start, goal):
        super().__init__(self.name)
        self.grid, self.blocked = grid, blocked
        self.start, self.goal = start, goal
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, self.topic, latched)
        self.overlay = self.create_publisher(MarkerArray, '/lesson/planning', latched)
        self.map_pub = self.create_publisher(OccupancyGrid, '/lesson/map', latched)
        self.create_subscription(PoseStamped, '/lesson/goal', self.set_goal, 1)
        self.create_subscription(PoseWithCovarianceStamped, '/lesson/start', self.set_start, 1)

        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.info.resolution = grid.resolution
        msg.info.height, msg.info.width = grid.free.shape
        msg.info.origin.position.x, msg.info.origin.position.y = grid.origin
        msg.info.origin.orientation.w = 1.
        msg.data = np.where(grid.free, 0, np.where(grid.unknown, -1, 100)).ravel().tolist()
        self.map_pub.publish(msg)
        self.plan(start, goal)

    def point(self, cell):
        x, y = self.grid.world(cell)
        return Point(x=float(x), y=float(y))

    def selection(self, pose):
        return self.grid.cell((pose.position.x, pose.position.y))

    def set_goal(self, msg):
        if msg.header.frame_id == 'map':
            self.plan(self.start, self.selection(msg.pose))

    def set_start(self, msg):
        if msg.header.frame_id == 'map':
            self.plan(self.selection(msg.pose.pose), self.goal)

    def compute(self, start, goal):
        route = astar(self.blocked, start, goal)
        point_route = astar(~self.grid.free, start, goal)
        save_path(self.grid, route)
        status = (f'A*  {route.cost*self.grid.resolution:.2f} m     '
                  f'Point  {point_route.cost*self.grid.resolution:.2f} m     '
                  f'Expanded  {len(route.expanded)}')
        return [(*self.grid.world(c), 0.) for c in route.path], point_route.path, route.expanded, status

    def plan(self, start, goal):
        try:
            self.track, self.reference, self.searched, status = self.compute(start, goal)
        except ValueError as exc:
            # Keep both endpoints and all outputs consistent with the last successful plan.
            if not hasattr(self, 'track'):
                raise
            self.get_logger().warning(str(exc))
            self.draw('No route  |  Previous route kept')
            return
        self.start, self.goal = start, goal
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in self.track:
            p = PoseStamped()
            p.header = msg.header
            p.pose.position = Point(x=float(x), y=float(y))
            p.pose.orientation.z = math.sin(yaw/2)
            p.pose.orientation.w = math.cos(yaw/2)
            msg.poses.append(p)
        self.path_pub.publish(msg)
        self.get_logger().info('PLAN ' + status)
        self.draw(status)

    def headings(self, add):
        """The grid-only lesson has no heading constraints."""

    def draw(self, status):
        result = MarkerArray()

        def add(kind, rgb, width, z):
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id, m.type = 'astar', len(result.markers), kind
            m.pose.orientation.w = 1.
            m.pose.position.z = z
            m.color.r, m.color.g, m.color.b, m.color.a = *rgb, 1.
            m.scale.x = m.scale.y = m.scale.z = width
            result.markers.append(m)
            return m

        def label(text, x, y, color, size=.105):
            m = add(Marker.TEXT_VIEW_FACING, color, size, .25)
            m.pose.position.x, m.pose.position.y, m.text = x, y, text

        def paint(mask, color, z):
            # Draw whole runs of adjacent cells to avoid point-size artifacts in RViz.
            line = add(Marker.LINE_LIST, color, self.grid.resolution * 1.01, z)
            edges = np.diff(np.pad(mask, ((0, 0), (1, 1))), axis=1)
            for row, col in zip(*np.nonzero(edges)):
                x, y = self.grid.world((col, row))
                line.points.append(Point(x=float(x-self.grid.resolution/2), y=float(y)))
            if not line.points:
                line.action = Marker.DELETE

        teal, orange = (.0, .50, .41), (.93, .36, .04)
        sand, blue = (.98, .88, .72), (.68, .85, .98)
        expanded = np.zeros_like(self.blocked)
        x, y = zip(*self.searched)
        expanded[y, x] = True
        paint(self.grid.unknown, (.69, .75, .80), .002)
        paint(~(self.grid.free | self.grid.unknown), (.15, .23, .32), .004)
        paint(self.grid.free, (.99, .99, 1.), .006)
        paint(self.blocked & self.grid.free, sand, .012)
        paint(expanded, blue, .022)
        if len(self.track) > 1:
            dotted = add(Marker.LINE_LIST, orange, .022, .063)
            cells = self.reference
            dotted.points = [self.point(cells[j]) for i in range(0, len(cells)-1, 4)
                             for j in (i, min(i+2, len(cells)-1))]
            add(Marker.LINE_STRIP, teal, .026, .085).points = [
                Point(x=float(x), y=float(y)) for x, y, _ in self.track]
        else:
            for _ in range(2):
                add(Marker.LINE_LIST, orange, .022, .063).action = Marker.DELETE
        for pose, color in [(self.track[0], (.13, .28, .72)), (self.track[-1], (.75, .08, .23))]:
            m = add(Marker.SPHERE, color, .105, .15)
            m.pose.position.x, m.pose.position.y = pose[:2]
        self.headings(add)
        label(self.labels[0], -1.24, 2.30, (.19, .91, .76))
        label(self.labels[1], -.22, 2.30, (1., .61, .26))
        label('Expanded', .85, 2.30, blue)
        label('Buffer', 1.58, 2.30, sand)
        label(status, 0., -.92, (.94, .96, 1.), .086 if len(status)>50 else .10)
        self.overlay.publish(result)


def run(grid, blocked, start, goal, planner=Planner):
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = planner(grid, blocked, start, goal)
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with subprocess.Popen(['rviz2', '-d', str(FilePath(__file__).with_name('astar.rviz'))]) as rviz:
        try:
            while not stopping and rviz.poll() is None:
                rclpy.spin_once(node, timeout_sec=.1)
            if not stopping and rviz.returncode:
                raise RuntimeError(f'RViz exited with {rviz.returncode}')
        finally:
            if rviz.poll() is None:
                rviz.terminate()
            node.destroy_node()
            rclpy.try_shutdown()
