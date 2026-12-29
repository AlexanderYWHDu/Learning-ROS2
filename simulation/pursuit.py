"""后轴中心跟踪。坐标单位为米，所有角度均为弧度。"""
import math
import numpy as np

WHEELBASE = 0.145
MAX_STEER = math.radians(25)
RADIUS = 0.50
LOOKAHEAD = 0.22


def reference(name):
    """三条路线都从原点沿 +x 起步。"""
    t = np.linspace(0, 2 * np.pi, 1201)
    if name in ('fixed', 'circle'):
        return RADIUS * np.column_stack((np.sin(t), 1 - np.cos(t)))
    if name in ('slam', 'drift'):
        return np.column_stack((1.10 * np.sin(t), 0.70 * (1 - np.cos(t))))
    if name == 's':
        x, y = 2.1 * t / (2 * np.pi), 0.20 * np.sin(t)
        heading = math.atan2(0.20, 2.1 / (2 * math.pi))
    elif name == 'eight':
        x, y = 1.65 * np.sin(t), 0.56 * np.sin(2 * t)
        heading = math.atan2(1.12, 1.65)
    else:
        raise ValueError(name)
    c, s = math.cos(heading), math.sin(heading)
    return np.column_stack((c * x + s * y, -s * x + c * y))


def rear_axle(x, y, yaw):
    # Gazebo 模型原点位于前后轴中间。
    return np.array([x - WHEELBASE / 2 * math.cos(yaw),
                     y - WHEELBASE / 2 * math.sin(yaw)])


def steering(rear, yaw, goal):
    dx, dy = goal - rear
    lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
    chord_sq = dx * dx + dy * dy
    if chord_sq < 1e-10:
        return 0.0
    delta = math.atan(2 * WHEELBASE * lateral / chord_sq)
    return max(-MAX_STEER, min(MAX_STEER, delta))


class Path:
    def __init__(self, name=None, *, points=None):
        self.points = reference(name) if points is None else np.asarray(points, dtype=float)
        if (self.points.ndim != 2 or self.points.shape[1] != 2 or len(self.points) < 2
                or not np.isfinite(self.points).all()):
            raise ValueError('Need at least two finite (x,y) points')
        self.segments = np.diff(self.points, axis=0)
        self.lengths = np.linalg.norm(self.segments, axis=1)
        if np.any(self.lengths <= 1e-10):
            raise ValueError('Repeated consecutive points')
        self.arc = np.r_[0., self.lengths.cumsum()]
        self.total = self.arc[-1]
        self.progress = 0.0

    def at(self, distance):
        return np.array([np.interp(distance, self.arc, col) for col in self.points.T])

    def update(self, rear, lookahead=LOOKAHEAD):
        # 只在上次进度附近投影。八字交点有两个合法位置，不能全局找最近点。
        start = max(0, self.arc.searchsorted(self.progress - 0.04) - 1)
        end = min(len(self.segments), self.arc.searchsorted(self.progress + 0.12))
        seg = self.segments[start:end]
        offsets = rear - self.points[start:end]
        frac = np.clip((offsets * seg).sum(axis=1) / self.lengths[start:end]**2, 0, 1)
        errors = np.linalg.norm(offsets - seg * frac[:, None], axis=1)
        k = errors.argmin()
        along = self.arc[start+k] + frac[k] * self.lengths[start+k]
        self.progress = max(self.progress, along)
        goal = self.at(self.progress + lookahead)
        return goal, float(errors[k])

    def finished(self, rear):
        return self.total - self.progress < 0.014 and np.linalg.norm(rear - self.points[-1]) < 0.035


def fitted_radius(samples):
    x, y = np.asarray(samples).T
    a, b, c = np.linalg.lstsq(np.column_stack((2*x, 2*y, np.ones_like(x))),
                              x*x + y*y, rcond=None)[0]
    return math.sqrt(a*a + b*b + c)
