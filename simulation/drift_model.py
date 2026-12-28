"""Planar pose operations, with angles in radians and positions in metres."""
import math

DISTANCE_SCALE = 1.05
YAW_PER_METRE = math.radians(3.0)


def wrap(angle):
    return math.remainder(angle, math.tau)


def advance(previous, current, estimate, scale=DISTANCE_SCALE, bias=YAW_PER_METRE):
    """Integrate each motion increment in the drifting frame, not the world frame."""
    dx, dy = current[0] - previous[0], current[1] - previous[1]
    extra = bias * math.hypot(dx, dy)
    angle = estimate[2] - previous[2] + extra / 2
    c, s = math.cos(angle), math.sin(angle)
    return (estimate[0] + scale * (c * dx - s * dy),
            estimate[1] + scale * (s * dx + c * dy),
            wrap(estimate[2] + wrap(current[2] - previous[2]) + extra))


def interpolate(a, b, fraction):
    return (a[0] + fraction * (b[0] - a[0]),
            a[1] + fraction * (b[1] - a[1]),
            wrap(a[2] + fraction * wrap(b[2] - a[2])))


def align(pose, origin, target):
    """One rigid change of reference from initial Gazebo to initial map pose."""
    angle = target[2] - origin[2]
    c, s = math.cos(angle), math.sin(angle)
    x, y = pose[0] - origin[0], pose[1] - origin[1]
    return (target[0] + c*x - s*y, target[1] + s*x + c*y, wrap(pose[2] + angle))
