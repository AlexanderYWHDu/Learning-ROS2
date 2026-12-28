"""Draw trajectories already expressed in a common, fixed map frame."""
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


class DriftView:
    def __init__(self, node):
        self.pub = node.create_publisher(MarkerArray, '/sim/tracking', 1)

    def draw(self, rows):
        markers = MarkerArray()

        def add(kind, rgb, width, z):
            m = Marker()
            m.header.frame_id = 'map'
            m.ns = 'drift'
            m.id = len(markers.markers)
            m.type = kind
            m.pose.orientation.w = 1.
            m.pose.position.z = z
            m.color.r, m.color.g, m.color.b = rgb
            m.color.a = 1.
            m.scale.x = m.scale.y = m.scale.z = width
            markers.markers.append(m)
            return m

        series = [('Truth', 1, (.01, .60, .34)), ('Odometry', 4, (.91, .18, .17)),
                  ('SLAM', 7, (.13, .35, .96))]
        for i, (name, col, color) in enumerate(series):
            z = .13 + .03*i
            label = add(Marker.TEXT_VIEW_FACING, color, .113, .25)
            label.pose.position.x = (i-1)*1.08
            label.pose.position.y = 2.28
            label.text = name
            if len(rows) > 1:
                # A thinner blue line keeps the green reference visible.
                line = add(Marker.LINE_STRIP, color, (.035, .023, .014)[i], z)
                line.points = [Point(x=r[col], y=r[col+1]) for r in rows]
            dot = add(Marker.SPHERE, color, (.10, .075, .055)[i], z+.01)
            dot.pose.position.x, dot.pose.position.y = rows[-1][col:col+2]

        info = add(Marker.TEXT_VIEW_FACING, (.92, .95, 1.), .104, .26)
        info.pose.position.y = -.94
        info.text = f'Error    Odom {rows[-1][10]*100:.1f} cm    SLAM {rows[-1][11]*100:.1f} cm'
        self.pub.publish(markers)
