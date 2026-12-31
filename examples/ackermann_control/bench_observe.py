"""Lesson 18. Passive MentorPi sampling. No command publishers or serial access."""
from collections import Counter
import math
import time

MOTOR = '/ros_robot_controller/set_motor'
SERVO = '/ros_robot_controller/pwm_servo/set_state'
BATTERY = '/ros_robot_controller/battery'
JOINTS = '/joint_states'
ODOMS = ('/odom_raw', '/odom')
TWISTS = ('/cmd_vel', '/controller/cmd_vel', '/app/cmd_vel')
REAR = ('wheel_lb_Joint', 'wheel_rb_Joint')


def rear_velocities(msg):
    """JointState arrays can be empty. Zero and missing data are different."""
    if len(msg.name) != len(msg.velocity) or len(set(msg.name)) != len(msg.name):
        return None
    values = dict(zip(msg.name, msg.velocity))
    if not all(k in values and math.isfinite(values[k]) for k in REAR):
        return None
    return tuple(values[k] for k in REAR)


def peak(values):
    if not values or not all(math.isfinite(v) for v in values):
        return 'UNKNOWN'
    return f'{max(map(abs, values)):.4f}'


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import JointState
    from nav_msgs.msg import Odometry
    from std_msgs.msg import UInt16
    from ros_robot_controller_msgs.msg import MotorsState, SetPWMServoState

    rclpy.init()
    node = rclpy.create_node('bench_observe', enable_rosout=False,
                             start_parameter_services=False)
    counts = Counter()
    battery, rear = [], []
    vx = {k: [] for k in ODOMS}
    types = {**dict.fromkeys(TWISTS, Twist), MOTOR: MotorsState, SERVO: SetPWMServoState,
             BATTERY: UInt16, JOINTS: JointState, **dict.fromkeys(ODOMS, Odometry)}
    start = time.monotonic()

    def record(topic, msg):
        counts[topic] += 1
        if topic in ODOMS:
            vx[topic].append(msg.twist.twist.linear.x)
        elif topic == BATTERY:
            battery.append(msg.data)
        elif topic == JOINTS:
            pair = rear_velocities(msg)
            if pair is not None:
                rear.append(pair)
        elif topic == MOTOR:
            targets = [(m.id, m.rps) for m in msg.data]
            print(f'+{time.monotonic()-start:.3f}s motor targets (id, RPS) {targets}')

    try:
        for topic, kind in types.items():
            node.create_subscription(kind, topic, lambda m, t=topic: record(t, m),
                                     qos_profile_sensor_data)
        start = time.monotonic()
        while time.monotonic() - start < 6:
            rclpy.spin_once(node, timeout_sec=0.05)
        for topic in (*types, '/controller_manager/joint_states'):
            pubs = sorted(p.node_namespace.rstrip('/') + '/' + p.node_name
                          for p in node.get_publishers_info_by_topic(topic))
            count = counts[topic] if topic in types else 'not sampled'
            print(f'{topic} messages={count} publishers={pubs}')
        print('battery mV:', (min(battery), max(battery)) if battery else 'UNKNOWN')
        for topic in ODOMS:
            print(topic, 'peak |vx| m/s:', peak(vx[topic]))
        print(f'rear velocity pairs: {len(rear)}/{counts[JOINTS]}',
              'peak |rad/s|:', peak([v for pair in rear for v in pair]))
        print('Physical stop UNKNOWN. Check feedback provenance and observe both wheels.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
