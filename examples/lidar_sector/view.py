"""RViz 只负责展示。所有图形随最后一帧在半秒后过期。"""
import math

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


def point(radius, angle):
    return Point(x=radius * math.cos(angle), y=radius * math.sin(angle))


def make_markers(scan, center, half, limit, hit, label):
    result = MarkerArray()

    def add(key, kind, color, size):
        marker = Marker()
        marker.header = scan.header
        marker.ns, marker.id, marker.type = 'sector', key, kind
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = size
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        marker.lifetime.nanosec = 500000000
        result.markers.append(marker)
        return marker

    dots = add(0, Marker.POINTS, (0.62, 0.72, 0.82), 0.022)
    dots.points = [
        point(r, scan.angle_min + i * scan.angle_increment)
        for i, r in enumerate(scan.ranges)
        if math.isfinite(r) and scan.range_min <= r <= scan.range_max
    ]
    outline = add(1, Marker.LINE_STRIP, (0.18, 0.72, 1.0), 0.012)
    arc = [point(limit, center - half + 2 * half * i / 60) for i in range(61)]
    outline.points = [Point(), *arc, Point()]

    color = (1.0, 0.8, 0.24)
    if hit is not None:
        color = (1.0, 0.3, 0.25) if hit[0] <= limit else (0.23, 0.92, 0.72)
    dot = add(2, Marker.SPHERE, color, 0.085)
    if hit is None:
        dot.action = Marker.DELETE
    else:
        dot.pose.position = point(*hit)

    text = add(3, Marker.TEXT_VIEW_FACING, color, 0.09)
    text.pose.position = Point(y=-1.05, z=0.1)
    text.text = label
    return result
