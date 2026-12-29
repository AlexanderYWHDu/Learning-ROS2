"""LaserScan points near the upcoming path. Simulation parameters, metres and seconds."""
import math
import numpy as np

from astar import inflate

STOP = .68
SLOW = .88
RELEASE = .76
TUBE = .15
STALE = .30
CLEAR_FRAMES = 3
WAIT = 5.


def project(scan, pose):
    """Project Gazebo's 360 degree lidar at the body centre into the map."""
    ranges = np.asarray(scan.ranges, dtype=float)
    step = scan.angle_increment
    if (scan.header.frame_id != 'lidar_frame' or not math.isfinite(scan.angle_min)
            or not math.isfinite(step) or not .0 < abs(step) < .04
            or not 6.2 < abs(step)*len(ranges) < 6.4
            or not 0 < scan.range_min < TUBE < SLOW < scan.range_max):
        return None
    good = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    # The simulated room is enclosed. A blind sector cannot be treated as free.
    if not good.any() or (np.diff(np.r_[np.flatnonzero(good), good.argmax()+len(good)]).max()
                          * abs(step) > .10):
        return None
    indices = np.flatnonzero(good & (ranges <= 1.05))
    theta = pose[2] + scan.angle_min + indices*step
    return np.column_stack((pose[0] + ranges[indices]*np.cos(theta),
                            pose[1] + ranges[indices]*np.sin(theta)))


def distance(points, pose, future):
    """Nearest return in the swept tube of upcoming base_link positions."""
    if not len(points):
        return math.inf
    centers = np.vstack((pose[:2], future))
    offsets = points[:, None, :] - centers[None, :, :]
    near = (np.sum(offsets**2, axis=2) <= TUBE**2).any(axis=1)
    if not near.any():
        return math.inf
    return float(np.linalg.norm(points[near]-pose[:2], axis=1).min())


def new_returns(grid, known, points):
    """Keep only points far enough from known static obstacles and map edges."""
    cells = np.floor((points-grid.origin)/grid.resolution).astype(int)
    x, y = cells.T
    inside = (x >= 0) & (y >= 0) & (x < known.shape[1]) & (y < known.shape[0])
    return points[inside][~known[y[inside], x[inside]]]


def temporary_mask(grid, points, pose):
    # Only the front face may be visible. Reserve 22 cm behind each return.
    if len(points) < 3:
        raise ValueError('Insufficient laser returns for a detour')
    rays = points - pose[:2]
    lengths = np.linalg.norm(rays, axis=1)
    if np.any(lengths < TUBE):
        raise ValueError('Obstacle too close to plan')
    unit = rays / lengths[:, None]
    depth = np.arange(0., .221, grid.resolution/2)
    shadow = points[:, None, :] + unit[:, None, :]*depth[None, :, None]
    x, y = np.floor((shadow.reshape(-1, 2)-grid.origin)/grid.resolution).astype(int).T
    free = np.ones_like(grid.free)
    ok = (x >= 0) & (y >= 0) & (x < free.shape[1]) & (y < free.shape[0])
    free[y[ok], x[ok]] = False
    return inflate(free, grid.resolution, .21)


class Gate:
    """A control tick may stop immediately. Only new scans count toward release."""
    def __init__(self):
        self.stamp = None
        self.clear = 0
        self.nearest = None
        self.hold = True
        self.still_since = None

    def invalidate(self):
        self.nearest = self.still_since = None
        self.hold, self.clear = True, 0

    def update(self, stamp, nearest):
        if (not math.isfinite(stamp) or (self.stamp is not None and stamp <= self.stamp)
                or nearest is None or math.isnan(nearest)):
            self.invalidate()
            return
        if self.stamp is not None and stamp-self.stamp >= STALE:
            self.invalidate()
        self.stamp, self.nearest = stamp, nearest
        if nearest <= STOP:
            self.hold, self.clear = True, 0
        elif self.hold:
            self.clear = self.clear+1 if nearest >= RELEASE else 0
            if self.clear >= CLEAR_FRAMES:
                self.hold = False

    def tick(self, t, speed):
        if self.stamp is None or self.nearest is None or not -.06 <= t-self.stamp < STALE:
            self.invalidate()
            return 'NO SCAN', 0.
        if self.hold:
            if speed >= .01 or self.nearest > STOP+.025:
                self.still_since = None
            elif self.still_since is None:
                self.still_since = t
            if self.still_since is not None and t-self.still_since >= WAIT:
                return 'REPLAN', 0.
            return 'WAITING', 0.
        self.still_since = None
        if self.nearest < SLOW:
            return 'SLOW', .045
        return 'CLEAR', .09
