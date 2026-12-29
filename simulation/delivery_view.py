"""RViz view of the simulated delivery. Display the plan and trace at base_link."""
import math

import numpy as np
from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from hybrid import wrap


def point(x, y):
    return Point(x=float(x), y=float(y))


def marker(array, name, kind, color, size, z):
    m = Marker()
    m.header.frame_id = 'map'
    m.ns, m.id, m.type = name, len(array.markers), kind
    m.pose.orientation.w = 1.
    m.pose.position.z = z
    m.color.r, m.color.g, m.color.b, m.color.a = *color, 1.
    m.scale.x = m.scale.y = m.scale.z = size
    array.markers.append(m)
    return m


class DeliveryView:
    def __init__(self, node):
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.room = node.create_publisher(MarkerArray, '/lesson/room', latched)
        self.live = node.create_publisher(MarkerArray, '/lesson/delivery', 1)
        grid = node.grid
        bg = MarkerArray()
        layers = [(grid.unknown, (.69, .75, .80)),
                  (~(grid.free | grid.unknown), (.15, .23, .32)),
                  (grid.free & ~node.blocked, (.98, .99, 1.)),
                  (grid.free & node.blocked, (.98, .88, .72))]
        for mask, color in layers:
            width = grid.resolution
            line = marker(bg, 'map', Marker.LINE_LIST, color, width*1.01, .0)
            edges = np.diff(np.pad(mask, ((0, 0), (1, 1))), axis=1)
            for row, col in zip(*np.nonzero(edges)):
                x, y = grid.world((col, row))
                line.points.append(point(x-width/2, y))
        self.room.publish(bg)

    def draw(self, node):
        live = MarkerArray()

        def add(kind, color, size, z):
            return marker(live, 'trip', kind, color, size, z)

        def label(text, x, y, color):
            m = add(Marker.TEXT_VIEW_FACING, color, .10, .28)
            m.pose.position.x, m.pose.position.y, m.text = x, y, text

        def line(points, color, width, z):
            m = add(Marker.LINE_STRIP, color, width, z)
            if len(points) > 1:
                m.points = points
            else:
                m.action = Marker.DELETE

        teal, orange, white = (.0, .61, .57), (.99, .47, .10), (.89, .93, .98)
        if node.state == 'LOCALIZING':
            add(Marker.CUBE, white, .01, .0).action = Marker.DELETEALL
            label('LOCALIZING', 0., 2.28, white)
            label('Waiting for AMCL fixes', 0., -.91, white)
            self.live.publish(live)
            return
        label('Hybrid A*', -1.33, 2.28, (0., .94, .83))
        label('AMCL' if node.localizer else 'Actual', -.54, 2.28, orange)
        if node.localizer:
            blue = (.41, .72, 1.)
            label('Truth', .10, 2.28, blue)
            line([point(*row[1:3]) for row in node.evaluation[::3]], (.18, .41, .94), .014, .07)
        demo = node.obstacle
        status = node.state
        if demo and status == 'DRIVING':
            status = demo.status
            if status == 'CLEAR':
                status = 'DETOUR' if demo.detours else 'DRIVING'
        label(status, .99, 2.28, white)
        if demo:
            # Ground-truth carton is for the viewer only. Red points come from /sim/scan.
            box = add(Marker.CUBE, (.84, .53, .21), .18, .10)
            box.pose.position.y = .20
            box.scale.y, box.scale.z = .20, .04
            if demo.fixture.state not in ('PRESENT', 'REMOVING'):
                box.action = Marker.DELETE
            hits = add(Marker.SPHERE_LIST, (.96, .04, .10), .031, .17)
            hits.points = [point(*xy) for xy in demo.returns]
            if not hits.points:
                hits.action = Marker.DELETE
            original = add(Marker.LINE_LIST, (.52, .54, .60), .018, .03)
            original.points = [point(*demo.original[j][:2])
                               for i in range(0, len(demo.original)-4, 8) for j in (i, i+4)]
            if not original.points:
                original.action = Marker.DELETE
        line([point(*p[:2]) for p in node.reference], teal, .041, .04)
        line([point(*row[1:3]) for row in node.rows[::3]], orange, .021, .06)
        arrow = add(Marker.ARROW, (.80, .06, .21), .03, .20)
        if node.target:
            x, y, yaw = node.target
            arrow.scale.y, arrow.scale.z = .09, .08
            arrow.points = [point(x, y), point(x+.18*math.cos(yaw), y+.18*math.sin(yaw))]
        else:
            arrow.action = Marker.DELETE
        x, y, yaw = node.pose
        car = add(Marker.CUBE, (.07, .17, .43), .21, .10)
        car.scale.y, car.scale.z = .126, .04
        car.pose.position.x, car.pose.position.y = x, y
        car.pose.orientation.z, car.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        nose = add(Marker.ARROW, white, .018, .15)
        nose.scale.y, nose.scale.z = .07, .055
        nose.points = [point(x-.06*math.cos(yaw), y-.06*math.sin(yaw)),
                       point(x+.09*math.cos(yaw), y+.09*math.sin(yaw))]
        ahead = add(Marker.SPHERE, (.70, .16, .91), .054, .22)
        if node.ahead is not None:
            ahead.pose.position.x, ahead.pose.position.y = map(float, node.ahead)
        else:
            ahead.action = Marker.DELETE
        if node.state == 'DRIVING':
            text = (f'{node.path.progress:.2f} / {node.path.total:.2f} m     '
                    f'Track error  {100*node.rows[-1][9]:.1f} cm')
            if node.localizer:
                text += f'     Pose error  {100*node.evaluation[-1][7]:.1f} cm'
            if demo:
                dist = demo.gate.nearest
                reading = '--' if dist is None or not math.isfinite(dist) else f'{100*dist:.0f} cm'
                text = (f'Path obstacle  {reading}    Speed  {node.rows[-1][-1]:.2f} m/s'
                        f'    Replans  {demo.detours}')
        elif node.state == 'STOPPING':
            text = 'Checking stop'
        elif node.target:
            dist = math.dist(node.pose[:2], node.target[:2])
            angle = math.degrees(abs(wrap(yaw-node.target.yaw)))
            text = f'Goal error  {100*dist:.1f} cm     Heading  {angle:.1f} deg'
            if node.localizer:
                actual = math.dist(node.world[:2], node.target[:2])
                actual_yaw = math.degrees(abs(wrap(node.world.yaw-node.target.yaw)))
                text = (f'AMCL  {100*dist:.1f} cm / {angle:.1f} deg     '
                        f'Truth  {100*actual:.1f} cm / {actual_yaw:.1f} deg')
        else:
            text = 'Drag 2D Goal Pose on free space'
        label(text, 0., -.91, white)
        self.live.publish(live)
