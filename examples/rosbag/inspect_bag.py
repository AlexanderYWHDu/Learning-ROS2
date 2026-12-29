"""Read a short MentorPi SQLite bag offline. No ROS node or topic is created."""
import argparse
from collections import Counter
from statistics import median

from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage

from mentorpi_preview.stop_logic import StopLogic


TYPES = {
    '/scan_raw': LaserScan, '/imu': Imu, '/odom_raw': Odometry, '/odom': Odometry,
    '/tf': TFMessage, '/tf_static': TFMessage, '/diagnostics': DiagnosticArray,
}


def inspect(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    for topic in reader.get_all_topics_and_types():
        cls = TYPES.get(topic.name)
        if cls is None or topic.type != f"{cls.__module__.split('.')[0]}/msg/{cls.__name__}":
            raise ValueError(f'Unexpected topic or type: {topic.name} {topic.type}')

    counts, states, issues = Counter(), Counter(), Counter()
    edges = set()
    max_vx = {}
    stamps, ages, distances = [], [], []
    logic = StopLogic()
    while reader.has_next():
        topic, data, recorded_ns = reader.read_next()
        msg = deserialize_message(data, TYPES[topic])
        counts[topic] += 1
        if topic == '/scan_raw':
            stamp = msg.header.stamp
            stamps.append(stamp.sec * 10**9 + stamp.nanosec)
            ages.append((recorded_ns - stamps[-1]) / 1e6)
            # 用录制时刻模拟原速接收，不使用今天的电脑时间或读取文件的速度。
            recorded = recorded_ns / 1e9
            logic.update(msg, recorded, recorded)
            states[logic.state] += 1
            if logic.distance is not None:
                distances.append(logic.distance)
        elif topic in ('/odom_raw', '/odom'):
            max_vx[topic] = max(max_vx.get(topic, 0.), abs(msg.twist.twist.linear.x))
        elif topic in ('/tf', '/tf_static'):
            for tf in msg.transforms:
                edges.add((tf.header.frame_id, tf.child_frame_id))
        elif topic == '/diagnostics':
            for status in msg.status:
                if status.level != status.OK:
                    issues[(status.name, int.from_bytes(status.level, 'little'), status.message)] += 1

    print('Messages:', dict(counts))
    if len(stamps) < 2:
        raise ValueError('Need at least two scans')
    gaps = [(b - a) / 1e6 for a, b in zip(stamps, stamps[1:])]
    print(f'Scan interval ms: median={median(gaps):.2f}, max={max(gaps):.2f}, '
          f'non-increasing={sum(g <= 0 for g in gaps)}')
    print(f'Record time minus scan stamp ms: median={median(ages):.2f}, max={max(ages):.2f}')
    print('Decisions per scan:', dict(states))
    if distances:
        print(f'Front distance m: min={min(distances):.3f}, '
              f'median={median(distances):.3f}, max={max(distances):.3f}')
    print('Max |vx| in m/s:', max_vx)
    print('TF edges:', ', '.join(f'{a}->{b}' for a, b in sorted(edges)))
    chain = [('odom', 'base_footprint'), ('base_footprint', 'base_link'),
             ('base_link', 'lidar_frame')]
    print('Missing lidar TF edges:', [edge for edge in chain if edge not in edges])
    print('Non-OK diagnostics:', dict(issues))
    print('Missing topics:', sorted(TYPES.keys() - counts.keys()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', help='Directory with metadata.yaml and .db3 files')
    inspect(parser.parse_args().bag)
