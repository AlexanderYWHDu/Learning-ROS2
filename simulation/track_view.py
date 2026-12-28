"""Gazebo ground markings and RViz overlays for the simulated course."""
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from pursuit import reference


def prepare(course, world_file, config):
    points = reference(course)
    mid = (points.min(axis=0) + points.max(axis=0)) / 2
    span = max(np.ptp(points, axis=0))
    scene = ET.parse(world_file)
    link = scene.find(".//link[@name='track']")
    # Marks have no collision geometry, so they cannot steer the wheels.
    for i in range(0, len(points)-1, 10):
        a, b = points[i], points[i+10]
        x, y = (a + b) / 2
        angle = math.atan2(*(b-a)[::-1])
        length = 0.75 * np.linalg.norm(b-a)
        link.append(ET.fromstring(f"""
          <visual name="dash_{i}">
            <pose>{x} {y} 0.001 0 0 {angle}</pose>
            <geometry><box><size>{length} 0.014 0.001</size></box></geometry>
            <material><ambient>1 0.7 0.26 1</ambient><diffuse>1 0.7 0.26 1</diffuse></material>
          </visual>"""))
    h = 5.0 if course in ('slam', 'drift') else 1.65 * span
    scene.find('.//gui/camera/pose').text = f'{mid[0]} {mid[1]-0.31*h} {h} 0 1.27 1.57079633'
    scene.write(world_file, encoding='utf-8', xml_declaration=True)
    if course in ('slam', 'drift'):
        Path(config).write_text(Path(__file__).with_name('slam.rviz').read_text())
        return
    template = Path(__file__).with_name('track.rviz.in').read_text()
    Path(config).write_text(template.format(x=mid[0], y=mid[1], scale=450/span))


def point(p):
    return Point(x=float(p[0]), y=float(p[1]))


class TrackView:
    def __init__(self, node, path, mapping=False):
        self.mapping = mapping
        self.pub = node.create_publisher(MarkerArray, '/sim/tracking', 1)
        self.path = path
        self.scale = float(max(np.ptp(path.points, axis=0)))
        self.mid = (path.points.min(axis=0) + path.points.max(axis=0)) / 2

    def draw(self, rows, rear, yaw, goal, error, done):
        result = MarkerArray()

        def add(kind, color, size, z):
            m = Marker()
            m.header.frame_id = 'odom' if self.mapping else 'world'
            m.ns, m.id, m.type = 'tracking', len(result.markers), kind
            m.pose.orientation.w = 1.0
            m.pose.position.z = z
            m.color.r, m.color.g, m.color.b, m.color.a = *color, 1.0
            m.scale.x = m.scale.y = m.scale.z = size * self.scale
            result.markers.append(m)
            return m

        gold, green, pink = (1., .72, .21), (.14, .9, .77), (1., .38, .57)
        if self.mapping:
            trace = add(Marker.LINE_STRIP, (0., .42, .40), .009, .12)
            trace.points = [point(row[1:3]) for row in rows[::3]] + [point(rear)]
            body = add(Marker.ARROW, (.08, .27, .81), .029, .15)
            body.scale.y, body.scale.z = .14, .10
            nose = rear + .22*np.array([math.cos(yaw), math.sin(yaw)])
            body.points = [point(rear), point(nose)]
            caption = add(Marker.TEXT_VIEW_FACING, (.88, .95, 1.), .049, .15)
            caption.pose.position.y = -.90
            caption.text = 'Lap complete' if done else f'Mapping   {100*self.path.progress/self.path.total:.0f}% of lap'
            self.pub.publish(result)
            return
        ref = add(Marker.LINE_LIST, gold, .014, 0.)
        ref.points = [point(self.path.points[i+j]) for i in range(0, 1200, 12) for j in (0, 8)]
        trace = add(Marker.LINE_STRIP, green, .006, .012)
        trace.points = [point(row[1:3]) for row in rows[::3]] + [point(rear)]
        if not done:
            add(Marker.LINE_STRIP, pink, .004, .021).points = [point(rear), point(goal)]
            target = add(Marker.SPHERE, pink, .029, .03)
            target.pose.position.x, target.pose.position.y = map(float, goal)
        else:
            # Overwrite the same marker IDs when the run ends.
            for _ in range(2):
                add(Marker.SPHERE, pink, .01, .03).action = Marker.DELETE
        body = add(Marker.ARROW, (.88, .95, 1.), .018, .06)
        body.scale.y = .048*self.scale
        body.scale.z = .035*self.scale
        nose = rear + .085*self.scale*np.array([math.cos(yaw), math.sin(yaw)])
        body.points = [point(rear), point(nose)]
        status = f'{"STOP" if done else "TRACK"}    {100*self.path.progress/self.path.total:.0f}%    error {error*1000:.1f} mm'
        for x, y, text, color in [(-.32, .635, 'Reference', gold), (0, .635, 'Actual', green),
                                  (.32, .635, 'Target', pink), (0, -.635, status, (.88, .95, 1.))]:
            caption = add(Marker.TEXT_VIEW_FACING, color, .036, .10)
            caption.pose.position.x = float(self.mid[0] + x*self.scale)
            caption.pose.position.y = float(self.mid[1] + y*self.scale)
            caption.text = text
        self.pub.publish(result)


if __name__ == '__main__':
    prepare(*sys.argv[1:])
