"""RViz overlay in the saved map's coordinate frame."""
import math

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


class ParticleView:
    def __init__(self, node):
        self.pub = node.create_publisher(MarkerArray, '/sim/localization', 1)

    def draw(self, points, rows, t):
        result = MarkerArray()

        def marker(kind, color, width, z):
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id, m.type = 'amcl', len(result.markers), kind
            m.pose.orientation.w = 1.
            m.pose.position.z = z
            m.color.r, m.color.g, m.color.b, m.color.a = *color, 1.
            m.scale.x = m.scale.y = m.scale.z = width
            result.markers.append(m)
            return m

        def caption(text, x, y, color):
            m = marker(Marker.TEXT_VIEW_FACING, color, .105, .25)
            m.text = text
            m.pose.position.x, m.pose.position.y = x, y

        particles = (.94, .42, .06)
        truth = (.01, .64, .35)
        amcl = (.16, .37, .97)
        caption('Truth', -1.22, 2.30, truth)
        caption(f'{len(points)} particles', 0., 2.30, particles)
        caption('AMCL', 1.22, 2.30, amcl)
        dots = marker(Marker.POINTS, particles, .015, .05)
        dots.points = [Point(x=float(x), y=float(y)) for x, y, _ in points]
        if rows:
            for col, color, size in [(1, truth, .07), (4, amcl, .036)]:
                x, y, yaw = rows[-1][col:col+3]
                arrow = marker(Marker.ARROW, color, size, .14 if col == 1 else .22)
                arrow.scale.y, arrow.scale.z = size*2.3, .11
                arrow.points = [Point(x=x, y=y), Point(x=x+.27*math.cos(yaw), y=y+.27*math.sin(yaw))]
            if len(rows) > 1:
                track = marker(Marker.LINE_STRIP, truth, .014, .08)
                track.points = [Point(x=r[1], y=r[2]) for r in rows]
            caption(f'{max(0., t):.1f} s     Position error  {rows[-1][-2]*100:.1f} cm'
                    f'     Yaw error  {rows[-1][-1]:.1f} deg', 0., -.90, (.92, .95, 1.))
        self.pub.publish(result)
