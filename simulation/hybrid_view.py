"""RViz adapter for heading-constrained planning on the same map as lesson 06."""
import math

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker

from astar_view import Planner
from hybrid import Pose, center, solve


class HybridPlanner(Planner):
    name = 'hybrid_lesson'
    topic = '/lesson/hybrid_path'
    labels = ('Hybrid A*', 'Grid A*')

    def selection(self, pose):
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        return Pose(pose.position.x, pose.position.y, yaw)

    def compute(self, start, goal):
        route, grid_route = solve(self.grid, self.blocked, start, goal)
        track = [center(s.rear) for s in route.samples]
        expanded = [self.grid.cell(p[:2]) for p in route.expanded]
        status = (f'Rear axle  {route.length:.2f} m     '
                  f'Goal  {math.degrees(goal.yaw):.0f} deg     '
                  f'Expanded  {len(expanded)}')
        return track, grid_route.path, expanded, status

    def headings(self, add):
        # Fixed number of marker IDs, even for a zero-length route.
        for index, color in [(0, (.13, .28, .72)), (-1, (.75, .08, .23))]:
            x, y, yaw = self.track[index]
            arrow = add(Marker.ARROW, color, .027, .21)
            arrow.scale.y, arrow.scale.z = .084, .064
            arrow.points = [Point(x=x, y=y),
                            Point(x=x+.175*math.cos(yaw), y=y+.175*math.sin(yaw))]
        tips = add(Marker.LINE_LIST, (.02, .25, .26), .015, .12)
        for x, y, yaw in self.track[27:-22:30]:
            for side in (-1, 1):
                tips.points.extend([Point(x=x, y=y),
                                    Point(x=x-.057*math.cos(yaw+side*.67),
                                          y=y-.057*math.sin(yaw+side*.67))])
        if not tips.points:
            tips.action = Marker.DELETE
