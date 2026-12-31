"""离线核对 MentorPi 3 号舵机的位置字段。无 ROS、网络或串口操作。"""
import math

CENTER = 1500
SPAN = 2000
DEMO_DEG = 4.5


def preview(angle_deg):
    """按车端静止转向分支计算名义位置，不推断实际前轮角度。"""
    if not math.isfinite(angle_deg) or abs(angle_deg) > DEMO_DEG:
        raise ValueError('Only small angles within the offline exercise range are allowed')
    position = CENTER + int(SPAN * angle_deg / 180)
    return {
        'state': [{'id': [3], 'position': [position], 'offset': []}],
        'duration': 0.5,
    }


def main():
    print('Offline preview only. No hardware connection.')
    for angle in (0., DEMO_DEG, 0., -DEMO_DEG, 0.):
        print(f'{angle:+4.1f} deg   {preview(angle)}')


if __name__ == '__main__':
    main()
