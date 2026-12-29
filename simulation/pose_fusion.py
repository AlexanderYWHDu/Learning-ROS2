"""Propagate a delayed AMCL fix to the current odometry time (SE(2))."""
import math
from collections import deque

from drift_model import align, interpolate, wrap


class PoseFusion:
    def __init__(self):
        self.history = deque(maxlen=120)
        self.anchor = None
        self.count = 0
        self.consecutive = 0

    def push(self, t, odom):
        self.history.append((t, odom))

    def correct(self, stamp, pose, variances):
        if not self.history or (self.anchor and stamp <= self.anchor[0]):
            return False
        if not all(math.isfinite(v) for v in (stamp, *pose, *variances)):
            return False
        if min(variances) < 0 or max(variances[:2]) > .06**2 or variances[2] > .10**2:
            return False
        if not self.history[0][0] <= stamp <= self.history[-1][0]:
            return False
        t1, p1 = self.history[-1]
        for t0, p0 in reversed(self.history):
            if t0 <= stamp:
                if t1-t0 > .15:
                    return False
                odom_at_fix = p0 if t0 == stamp else interpolate(p0, p1, (stamp-t0)/(t1-t0))
                if self.anchor:
                    predicted = align(odom_at_fix, self.anchor[1], self.anchor[2])
                    if (math.dist(predicted[:2], pose[:2]) > .10
                            or abs(wrap(predicted[2]-pose[2])) > .20):
                        return False
                if self.anchor and stamp-self.anchor[0] > .8:
                    self.consecutive = 0
                self.anchor = (stamp, odom_at_fix, pose)
                self.count += 1
                self.consecutive += 1
                return True
            t1, p1 = t0, p0
        return False

    def current(self):
        if self.consecutive < 3:
            return None
        t, odom = self.history[-1]
        stamp, odom_at_fix, map_at_fix = self.anchor
        if t-stamp > .8:
            return None
        return align(odom, odom_at_fix, map_at_fix)
