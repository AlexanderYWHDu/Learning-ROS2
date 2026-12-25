"""低速自行车模型。参考点为后轴中心，左右轮速度均以前进为正。"""
import math
from dataclasses import dataclass

# 车上 odom_publisher_node.py 第 86 行的配置，尚未实测标定。
WHEELBASE = 0.145
TRACK = 0.133
# 以下三个值是本地练习参数，不代表车端固件的限制。
MAX_SPEED = 0.10
MAX_STEER_DEG = 25.0
TIMEOUT = 0.25


@dataclass(frozen=True)
class Motion:
    speed: float = 0.0
    steer_deg: float = 0.0
    yaw_rate: float = 0.0
    left: float = 0.0
    right: float = 0.0


def compute(speed, steer_deg, age=0.0):
    """输入速度 m/s、等效前轮转角 °、指令年龄 s。角速度单位 rad/s。"""
    if not all(math.isfinite(x) for x in (speed, steer_deg, age)):
        return Motion()
    if not 0 <= age < TIMEOUT or speed == 0:
        return Motion()

    v = max(-MAX_SPEED, min(MAX_SPEED, speed))
    delta = max(-MAX_STEER_DEG, min(MAX_STEER_DEG, steer_deg))
    omega = v * math.tan(math.radians(delta)) / WHEELBASE
    left = v - omega * TRACK / 2
    right = v + omega * TRACK / 2
    return Motion(v, delta, omega, left, right)
