from unittest.mock import patch

from mentorpi_bringup import check_sources as check


def topic_info(publishers, subscribers):
    def endpoint(name, kind):
        namespace, _, node = name.rpartition('/')
        return (f'Node name: {node}\nNode namespace: {namespace or "/"}\n'
                f'Topic type: example\nEndpoint type: {kind}\n')
    return (f'Publisher count: {len(publishers)}\n'
            + ''.join(endpoint(n, 'PUBLISHER') for n in publishers)
            + f'Subscription count: {len(subscribers)}\n'
            + ''.join(endpoint(n, 'SUBSCRIPTION') for n in subscribers))


def run(extra=None):
    def query(cmd, **kwargs):
        assert cmd == ['ros2', 'topic', 'info', cmd[3], '-v']
        assert cmd[3] in check.BASELINE
        return (extra or {}).get(cmd[3], topic_info(*check.BASELINE[cmd[3]]))
    with patch.object(check.subprocess, 'check_output', side_effect=query):
        return check.main()


def test_idle_graph():
    assert run() == 0


def test_bypass():
    motor = '/ros_robot_controller/set_motor'
    assert run({motor: topic_info([check.DRIVER, '/hand_gesture'], [check.BOARD])}) == 1


def test_duplicated_driver():
    assert run({'/cmd_vel': topic_info([], [check.DRIVER, check.DRIVER])}) == 1


def test_namespaces():
    assert run({'/app/cmd_vel': topic_info([], ['/other/odom_publisher'])}) == 1


def test_missing_topic():
    assert run({'/cmd_vel': 'unknown topic'}) == 2


def test_partial_output():
    text = topic_info([], [check.DRIVER]).replace('Publisher count: 0', 'Publisher count: 1')
    assert run({'/cmd_vel': text}) == 2
