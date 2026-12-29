"""直行停车预览。距离均相对于雷达原点，单位为米。"""
import math

STOP = 0.50
RESUME = 0.65
TIMEOUT = 0.30
CLEAR_FRAMES = 3


def front_distance(scan):
    """检查正前方 ±30°。每个 10° 区段都需要足够的有效测量。"""
    step = scan.angle_increment
    if (scan.header.frame_id != 'lidar_frame' or not math.isfinite(scan.angle_min)
            or not math.isfinite(step) or step == 0
            or not math.isfinite(scan.range_max)
            or not 0 < scan.range_min < STOP < RESUME < scan.range_max):
        return None
    bins = [0] * 6
    nearest = math.inf
    for i, r in enumerate(scan.ranges):
        angle = math.degrees(math.remainder(scan.angle_min + i * step, math.tau))
        if abs(angle) > 30 or not math.isfinite(r) or not scan.range_min <= r <= scan.range_max:
            continue
        nearest = min(nearest, r)
        bins[min(5, int((angle + 30) / 10))] += 1
    # 已经发现近障碍时直接停车，其他部分缺数据也不能抵消它。
    if nearest <= STOP:
        return nearest
    required = max(1, math.ceil(0.6 * 10 / abs(math.degrees(step)) - 1e-6))
    return nearest if min(bins) >= required else None


class StopLogic:
    def __init__(self):
        self.last_seen = None
        self.last_stamp = None
        self.distance = None
        self.hold('WAIT')

    def hold(self, reason):
        self.state = reason
        self.clear_count = 0
        if reason not in ('NEAR', 'HOLD'):
            self.distance = None

    def update(self, scan, now, wall):
        stamp = scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec
        if not -0.05 <= wall - stamp / 1e9 < TIMEOUT:
            self.hold('STALE')
            return
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.hold('OLD FRAME')
            return
        if self.last_seen is not None and now - self.last_seen >= TIMEOUT:
            self.hold('TIMEOUT')
        self.last_stamp, self.last_seen = stamp, now
        self.distance = distance = front_distance(scan)
        if distance is None:
            self.hold('UNKNOWN')
        elif distance <= STOP:
            self.hold('NEAR')
        elif self.state != 'GO':
            if distance >= RESUME:
                self.clear_count += 1
                self.state = 'GO' if self.clear_count >= CLEAR_FRAMES else 'CHECK'
            else:
                self.hold('HOLD')

    def output(self, now, wall):
        if self.last_seen is not None:
            if now - self.last_seen >= TIMEOUT:
                self.hold('TIMEOUT')
            elif not -0.05 <= wall - self.last_stamp / 1e9 < TIMEOUT:
                self.hold('STALE')
        return self.state, 0.05 if self.state == 'GO' else 0.0
