"""Compare raw vs centered scans using the installed RF2O, in a private ROS domain."""
import argparse
import copy
import math
import os
from pathlib import Path
import subprocess
import time

DOMAIN = 96
N = 400
STEP = 2 * math.pi / N


def check_grid(scan):
    if (len(scan.ranges) != N or len(scan.intensities) not in (0, N)
            or not math.isclose(scan.angle_min, 0., abs_tol=1e-5)
            or not math.isclose(scan.angle_increment, STEP, abs_tol=1e-6)
            or not math.isclose(scan.angle_max, (N - 1) * STEP, abs_tol=1e-4)):
        raise ValueError('Expected MentorPi 400 rays from 0 to 359.1 degrees')


def centered(scan):
    """RF2O ignores angle_min. Drop the single rear ray for exact symmetry."""
    check_grid(scan)
    result = copy.deepcopy(scan)
    mid = N // 2
    result.ranges = scan.ranges[mid+1:] + scan.ranges[:mid]
    if len(scan.intensities):
        result.intensities = scan.intensities[mid+1:] + scan.intensities[:mid]
    result.angle_max = (mid - 1) * scan.angle_increment
    result.angle_min = -result.angle_max
    # RF2O treats each scan as a snapshot. Reordered rays are not time ordered.
    result.time_increment = 0.
    return result


def room(x):
    """Distances to walls at x=-1.5, 2.5 and y=-1, 2, with zero yaw."""
    for i in range(N):
        dx, dy = math.cos(i * STEP), math.sin(i * STEP)
        tx = ((2.5 if dx > 0 else -1.5) - x) / dx if abs(dx) > 1e-10 else math.inf
        ty = (2. if dy > 0 else -1.) / dy if abs(dy) > 1e-10 else math.inf
        yield min(tx, ty)


def synthetic():
    from sensor_msgs.msg import LaserScan
    import random
    rng = random.Random(18)
    frames = []
    for i in range(31):
        # Five intervals at rest, 20 steps of 1 cm, then hold.
        x = max(0, min(i - 5, 20)) * .01
        m = LaserScan()
        m.header.frame_id = 'lidar_frame'
        m.header.stamp.sec = 100 + i // 10
        m.header.stamp.nanosec = i % 10 * 100_000_000
        m.angle_min, m.angle_max, m.angle_increment = 0., (N-1)*STEP, STEP
        m.range_min, m.range_max, m.scan_time = .05, 12., .1
        # Perfectly identical scans can produce a stale timestamp on this build.
        m.ranges = [d + rng.uniform(-.0005, .0005) for d in room(x)]
        frames.append(m)
    return frames


def capture():
    """The live graph only gets a temporary subscription. Keep scans in RAM."""
    import rclpy
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init(args=[])
    node = rclpy.create_node('lesson18_reader', enable_rosout=False,
                             start_parameter_services=False)
    frames = []
    try:
        node.create_subscription(LaserScan, '/scan_raw', frames.append, qos_profile_sensor_data)
        deadline = time.monotonic() + 12
        while len(frames) < 61 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if len(frames) < 61:
            raise RuntimeError('Insufficient live scans')
        return frames
    finally:
        node.destroy_node()
        rclpy.shutdown()


def run_case(node, binary, name, frames):
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    prefix = '/lesson18/' + name
    received = []
    pub = node.create_publisher(LaserScan, prefix + '/scan', 5)
    sub = node.create_subscription(Odometry, prefix + '/odom', received.append, 10)
    args = [binary, '--ros-args', '--log-level', 'error', '--disable-rosout-logs',
            '--disable-external-lib-logs', '-r', '__node:=rf2o_' + name,
            '-p', 'laser_scan_topic:=' + prefix + '/scan',
            '-p', 'odom_topic:=' + prefix + '/odom',
            '-p', 'publish_tf:=false', '-p', 'base_frame_id:=lidar_frame',
            '-p', 'odom_frame_id:=test_origin', '-p', "init_pose_from_topic:=''",
            '-p', 'freq:=20.0']
    proc = subprocess.Popen(args, stdout=subprocess.DEVNULL)

    def wait_for(condition, seconds):
        deadline = time.monotonic() + seconds
        while not condition():
            if proc.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError(f'{name}: exit={proc.poll()} odom_count={len(received)}')
            rclpy.spin_once(node, timeout_sec=.02)
    try:
        wait_for(lambda: pub.get_subscription_count() == 1 and
                 node.count_publishers(prefix + '/odom') == 1, 6)
        time.sleep(.25)
        for i, frame in enumerate(frames):
            pub.publish(frame)
            if i == 0:
                time.sleep(.2)  # RF2O initializes on the first scan without publishing.
                continue
            wait_for(lambda: len(received) == i, 2)
            m = received[-1]
            if (m.header.stamp != frame.header.stamp or m.child_frame_id != 'lidar_frame'
                    or m.header.frame_id != 'test_origin'):
                raise RuntimeError(f'{name} {i} expected {frame.header}, got {m.header} {m.child_frame_id}')
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        node.destroy_subscription(sub)
        node.destroy_publisher(pub)

    poses = []
    for m in received:
        p, q = m.pose.pose.position, m.pose.pose.orientation
        pose = p.x, p.y, math.degrees(2 * math.atan2(q.z, q.w))
        if not all(map(math.isfinite, pose)):
            raise ValueError('Non-finite estimate')
        poses.append(pose)
    x, y, yaw = poses[-1]
    x0, y0, yaw0 = poses[0]
    print(f'{name} first x={x0:.6f}m y={y0:.6f}m yaw={yaw0:.4f}deg '
          f'change_from_first={math.hypot(x-x0, y-y0):.6f}m '
          f'dyaw={math.remainder(yaw-yaw0,360):.4f}deg')
    peak = max(math.hypot(px, py) for px, py, _ in poses)
    print(f'{name} outputs={len(poses)} x={x:.6f}m y={y:.6f}m '
          f'yaw={yaw:.4f}deg peak_distance={peak:.6f}m', flush=True)
    return x


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--capture', action='store_true', help='also sample 61 real scans')
    args = parser.parse_args()
    if int(os.environ.get('ROS_DOMAIN_ID', '0')) == DOMAIN:
        raise RuntimeError('Choose an unused test domain distinct from the robot')
    from ament_index_python.packages import get_package_prefix
    package = 'rf2o_laser_odometry'
    binary = Path(get_package_prefix(package)) / 'lib' / package / (package + '_node')
    live = capture() if args.capture else []
    os.environ.update(ROS_DOMAIN_ID=str(DOMAIN), ROS_LOCALHOST_ONLY='1')
    import rclpy
    rclpy.init(args=[], domain_id=DOMAIN)
    node = rclpy.create_node('lesson18_replay', enable_rosout=False, start_parameter_services=False)
    try:
        frames = synthetic()
        raw = run_case(node, binary, 'raw', frames)
        fixed = run_case(node, binary, 'centered', [centered(m) for m in frames])
        print(f'expected +0.200 m; errors {raw-.2:+.5f} m, {fixed-.2:+.5f} m')
        if live:
            if any(m.header.frame_id != 'lidar_frame' for m in live):
                raise ValueError('Unexpected lidar frame')
            stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in live]
            if any(b <= a for a, b in zip(stamps, stamps[1:])):
                raise ValueError('Non-increasing scan timestamps')
            print(f'capture duration {(stamps[-1]-stamps[0])*1e-9:.3f}s')
            run_case(node, binary, 'recorded', [centered(m) for m in live])
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
