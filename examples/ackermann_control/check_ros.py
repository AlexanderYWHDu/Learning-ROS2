"""在离线 ROS 域中订阅预览话题，独立检查超时后的实际输出。"""
import os
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist


def run_case(observer, events, angle, expected_omega):
    events.clear()
    with subprocess.Popen([sys.executable, str(Path(__file__).with_name('preview.py')),
                           '--steer-deg', str(angle)]) as proc:
        try:
            deadline = time.monotonic() + 6
            while proc.poll() is None and time.monotonic() < deadline:
                rclpy.spin_once(observer, timeout_sec=0.05)
            if proc.poll() != 0:
                raise RuntimeError('Preview exited with an error or timed out')
        finally:
            if proc.poll() is None:
                proc.terminate()

    moving = [i for i, (v, _) in enumerate(events) if v != 0.0]
    assert moving, 'No moving preview messages received'
    for i in moving:
        v, omega = events[i]
        assert abs(v - 0.1) < 1e-6 and abs(omega - expected_omega) < 0.001, events[i]
    tail = events[moving[-1] + 1:]
    assert len(tail) >= 5 and all(m == (0.0, 0.0) for m in tail), tail
    print(f'PASS  request={angle:+} deg  zero messages after timeout={len(tail)}')


def main():
    os.environ.update(ROS_DOMAIN_ID='78', ROS_LOCALHOST_ONLY='1')
    rclpy.init(args=[])
    observer = rclpy.create_node('preview_test')
    events = []
    observer.create_subscription(Twist, '/lesson/ackermann/preview',
                                 lambda m: events.append((m.linear.x, m.angular.z)), 10)
    try:
        for angle, expected in [(20, 0.251), (-35, -0.322), (0, 0.0)]:
            run_case(observer, events, angle, expected)
    finally:
        observer.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
