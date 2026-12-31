"""第 16 节：只在电脑内存中演示目标轮速、上层退出和下层失联。"""
from dataclasses import dataclass
import math
import multiprocessing as mp
import time

from authority import COMMAND_MS, PreviewGate, Request
from model import compute


DIAMETER_M = 0.067
BOARD_MS = 300  # 假设的下层超时，只用于对照实验，未知实车有没有此功能


def motor_targets(speed, steer_deg=0.0):
    """返回通道 2、4 的目标 RPS。沿用 model.py 的课程限幅。"""
    motion = compute(speed, steer_deg)
    if motion.speed == 0:
        return 0., 0.
    circumference = math.pi * DIAMETER_M
    # 按厂商代码 [0, -vr, 0, vl] 的数值顺序。车主确认 M2 左后、M4 右后。
    return -motion.left / circumference, motion.right / circumference


@dataclass
class BoardModel:
    """只模拟最后的速度目标，不模拟轮胎、惯性、PID 或真实固件。"""

    timeout_ms: int | None
    last_frame_ms: int | None = None
    target: float = 0.0

    def tick(self, now_ms, frame=None):
        # None 表示没收到消息，0.0 表示明确收到停车消息。
        if frame is not None:
            self.last_frame_ms = now_ms
            self.target = frame
        elif (self.last_frame_ms is not None and self.timeout_ms is not None
              and now_ms - self.last_frame_ms >= self.timeout_ms):
            self.target = 0.0
        return self.target


def sender(pipe):
    """子进程只发送 5 个非零请求，然后退出，故意不发最后一个零。"""
    with pipe:
        for i in range(5):
            if i:
                time.sleep(0.05)
            pipe.send(0.05)


def run_process_demo():
    """进程 A 发模拟请求，进程 B（本程序）独立判断超时。"""
    ctx = mp.get_context('spawn')
    reader, writer = ctx.Pipe(duplex=False)
    child = ctx.Process(target=sender, args=(writer,))
    child.start()
    writer.close()
    gate = PreviewGate()
    count = 0
    previous = None
    deadline = time.monotonic() + 5
    disconnected = False
    try:
        while time.monotonic() < deadline:
            speed = None
            if not disconnected:
                try:
                    if reader.poll():
                        speed = reader.recv()
                except (EOFError, BrokenPipeError):
                    disconnected = True  # 不靠 EOF 触发归零，继续检查时钟
            now = time.monotonic_ns() // 1_000_000
            if speed is not None:
                if count == 0:
                    gate.step(now - 1, 'GO', [Request('auto', now - 1, 0.)], arm='auto')
                count += 1
                last_rx = now
            if count:
                requests = [] if speed is None else [Request('auto', now, speed)]
                reason, value = gate.step(now, 'GO', requests)
                if reason != previous:
                    print(f'{reason}  age={now-last_rx} ms  preview={value:.2f} m/s')
                    previous = reason
                if reason == 'CMD_TIMEOUT':
                    if count != 5 or value != 0 or child.exitcode != 0:
                        raise RuntimeError('Sender did not finish normally before timeout')
                    return now - last_rx
            time.sleep(0.01)
        raise RuntimeError('No timeout observed')
    finally:
        reader.close()
        child.join(timeout=1)


def link_demo():
    """固定时间线。指令源停发后，上层每 50 ms 重发一次，直到上层超时。"""
    gate = PreviewGate()
    gate.step(0, 'GO', [Request('auto', 0, 0.)], arm='auto')
    normal, hold, guarded = BoardModel(None), BoardModel(None), BoardModel(BOARD_MS)
    for age in range(0, COMMAND_MS + BOARD_MS + 1, 50):
        now = age + 50
        req = [Request('auto', now, 0.05)] if age == 0 else []
        _, output = gate.step(now, 'GO', req)
        # 对照组中，最后一个非零目标之后通信中断，所有零速都丢失。
        delivered = output if age < COMMAND_MS else None
        yield (age, normal.tick(now, output), hold.tick(now, delivered),
               guarded.tick(now, delivered))


def main():
    print('OFFLINE ONLY | simulated targets in revolutions per second')
    for v, delta in [(0., 0.), (0.05, 0.), (-0.05, 0.), (0.05, 9.), (0.05, -9.)]:
        m2, m4 = motor_targets(v, delta)
        print(f'v={v:+.2f}  delta={delta:+.0f}  M2={m2:+.6f}  M4={m4:+.6f}')
    print('A. Sender exits. Separate observer keeps running.')
    run_process_demo()
    print('B. Simulated board speed targets in m/s. Time since last upstream request.')
    print('  ms   delivered   link_lost   link_lost_with_300ms_timeout')
    for age, normal, hold, guarded in link_demo():
        print(f'{age:4d} {normal:11.2f} {hold:11.2f} {guarded:23.2f}')


if __name__ == '__main__':
    main()
