"""第 15 节。纯 Python 直行控制权实验，所有时间和输入都由本地脚本模拟。"""
from dataclasses import dataclass
import math

from model import TIMEOUT, compute


COMMAND_MS = round(TIMEOUT * 1000)  # 沿用第一个预览练习的 250 ms
SOURCES = ('auto', 'manual')


@dataclass(frozen=True)
class Request:
    source: str
    stamp_ms: int  # 模拟指令生成时间，与实验时钟同源
    speed: float


class PreviewGate:
    """用显式选源和故障后重新授权演示控制权管理。没有 ROS 或硬件接口。"""

    def __init__(self):
        self.owner = None
        self.last = None
        self.now_ms = -1

    def lock(self, reason):
        self.owner = self.last = None
        return reason, 0.0

    def step(self, now_ms, scan_state, requests=(), *, arm=None, stop=False):
        """每个时刻输入零条或多条新请求，返回 (判断原因, 预览速度)。"""
        if not isinstance(now_ms, int) or now_ms <= self.now_ms:
            return self.lock('CLOCK_ERROR')
        self.now_ms = now_ms
        if stop:
            return self.lock('STOP')
        if scan_state != 'GO':
            return self.lock('SCAN_BLOCKED')
        # 同一周期内出现不同来源时，不按到达顺序选择赢家。
        if len({req.source for req in requests}) > 1:
            return self.lock('CONFLICT')
        if self.owner is not None:
            # 必须先检查旧请求是否超时，不能让刚恢复的请求掩盖中断。
            if now_ms - self.last.stamp_ms >= COMMAND_MS:
                return self.lock('CMD_TIMEOUT')
            if arm is not None or any(req.source != self.owner for req in requests):
                return self.lock('CONFLICT')
        elif arm is None:
            return self.lock('LOCKED')
        elif (arm not in SOURCES or len(requests) != 1 or requests[0].source != arm
              or requests[0].speed != 0 or requests[0].stamp_ms != now_ms):
            return self.lock('NEED_FRESH_ZERO')
        else:
            self.owner, self.last = arm, requests[0]
            return 'ARMED', 0.0

        for req in requests:
            if (not isinstance(req.stamp_ms, int)
                    or not self.last.stamp_ms < req.stamp_ms <= now_ms
                    or not math.isfinite(req.speed) or req.speed < 0):
                return self.lock('INVALID')
            self.last = req
        if self.last.speed == 0:
            return 'ZERO', 0.0
        return 'PREVIEW', compute(self.last.speed, 0.0).speed


def main():
    gate = PreviewGate()
    last_value = 0.0
    print('  ms  input                   last_value  gate_mps   reason')
    # 为了单独观察控制权，这里假设前方持续通过检查。最后两行注入雷达故障。
    for ms, items, arm, scan in [
        (0, [('auto', 0.)], 'auto', 'GO'),
        (50, [('auto', 0.05)], None, 'GO'),
        (100, [('auto', 0.), ('manual', 0.08)], None, 'GO'),
        (150, [('auto', 0.05)], None, 'GO'),
        (200, [('auto', 0.)], 'auto', 'GO'),
        (250, [('auto', 0.05)], None, 'GO'),
        (450, [], None, 'GO'),
        (500, [], None, 'GO'),
        (550, [('auto', 0.05)], None, 'GO'),
        (600, [('manual', 0.)], 'manual', 'GO'),
        (650, [('manual', 0.05)], None, 'GO'),
        (700, [('manual', 0.05)], None, 'NEAR'),
        (750, [('manual', 0.05)], None, 'GO'),
    ]:
        commands = [Request(source, ms, v) for source, v in items]
        if commands:
            last_value = commands[-1].speed
        reason, speed = gate.step(ms, scan, commands, arm=arm)
        label = ','.join(f'{source}={v:.2f}' for source, v in items) or '-'
        print(f'{ms:4}  {label:23} {last_value:10.2f} {speed:9.2f}   {reason}')


if __name__ == '__main__':
    main()
