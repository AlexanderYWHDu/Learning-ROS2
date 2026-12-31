"""Compare five MentorPi topics to a proposed idle test bench. ROS CLI queries only."""
import re
import subprocess
import sys


DRIVER = '/odom_publisher'
BOARD = '/ros_robot_controller'
# The proposed baseline has no upstream command source connected yet.
BASELINE = {
    '/cmd_vel': ([], [DRIVER]),
    '/controller/cmd_vel': ([], [DRIVER]),
    '/app/cmd_vel': ([], [DRIVER]),
    '/ros_robot_controller/set_motor': ([DRIVER], [BOARD]),
    '/ros_robot_controller/pwm_servo/set_state': ([DRIVER], [BOARD]),
}


def endpoints(report):
    """Read ROS 2 Humble's verbose text, including namespaces and duplicate names."""
    results = {'PUBLISHER': [], 'SUBSCRIPTION': []}
    for block in report.split('Node name: ')[1:]:
        fields = dict(line.split(': ', 1) for line in block.splitlines()[1:] if ': ' in line)
        name = block.splitlines()[0].strip()
        namespace = fields['Node namespace'].strip().rstrip('/')
        results[fields['Endpoint type'].strip()].append(f'{namespace}/{name}')
    for kind, title in [('PUBLISHER', 'Publisher'), ('SUBSCRIPTION', 'Subscription')]:
        count = re.search(rf'^{title} count: (\d+)\s*$', report, re.MULTILINE)
        if count is None or int(count[1]) != len(results[kind]):
            raise ValueError(f'Incomplete {kind} list')
    return sorted(results['PUBLISHER']), sorted(results['SUBSCRIPTION'])


def main():
    """0 matches the idle graph, 1 indicates differences, 2 means incomplete."""
    differences = 0
    for topic, expected in BASELINE.items():
        try:
            text = subprocess.check_output(
                ['ros2', 'topic', 'info', topic, '-v'], text=True, timeout=10)
            actual = endpoints(text)
        except (OSError, subprocess.SubprocessError, KeyError, IndexError, ValueError) as error:
            print(f'UNKNOWN {topic}  {error}', file=sys.stderr)
            return 2
        differences += int(actual != expected)
        print(f'{"DIFF" if actual != expected else "SAME"} {topic}')
        print('  publishers  ', ', '.join(actual[0]) or '-')
        print('  subscribers ', ', '.join(actual[1]) or '-')
    print(f'{differences} differences. Snapshot only. No motion authorization.')
    return int(differences > 0)


if __name__ == '__main__':
    sys.exit(main())
