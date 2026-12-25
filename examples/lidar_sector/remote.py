"""只从 MentorPi 订阅 /scan_raw，在电脑本地重新发布 LaserScan。"""
import json
import math
import signal
import sys
from ipaddress import IPv4Address
from threading import Event, Thread

import rclpy
import websocket
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

from sector import SectorReader


def decode_scan(msg):
    scan = LaserScan()
    scan.header.frame_id = msg['header']['frame_id']
    stamp = msg['header']['stamp']
    scan.header.stamp.sec = stamp['sec']
    scan.header.stamp.nanosec = stamp['nanosec']
    for name in ('angle_min', 'angle_max', 'angle_increment', 'time_increment',
                 'scan_time', 'range_min', 'range_max'):
        setattr(scan, name, float(msg[name]))
    # rosbridge 用 null 表示非有限数，保留下标才能还原每束激光的方向。
    for name in ('ranges', 'intensities'):
        values = [math.nan if x is None else float(x) for x in msg[name]]
        setattr(scan, name, values)
    return scan


def receive(url, publisher, logger, stop):
    # 网络等待在单独线程里，主线程继续调度 SectorReader.on_scan。
    while not stop.is_set() and rclpy.ok():
        conn = None
        try:
            conn = websocket.create_connection(url, timeout=3)
            conn.send(json.dumps({'op': 'subscribe', 'topic': '/scan_raw',
                                  'queue_length': 1}))
            first = True
            while not stop.is_set() and rclpy.ok():
                packet = json.loads(conn.recv())
                if packet.get('op') == 'status' and packet.get('level') == 'error':
                    raise ValueError(packet.get('msg', 'rosbridge error'))
                if packet.get('op') != 'publish' or packet.get('topic') != '/scan_raw':
                    continue
                scan = decode_scan(packet['msg'])
                if stop.is_set() or not rclpy.ok():
                    return
                publisher.publish(scan)
                if first:
                    logger.info(f'{url} | {scan.header.frame_id} | {len(scan.ranges)} beams')
                    first = False
        except (websocket.WebSocketException, OSError, ValueError, KeyError, TypeError) as exc:
            if not stop.is_set() and rclpy.ok():
                logger.warning(f'{url} | {exc} | retrying in 2 s')
        finally:
            if conn is not None:
                conn.close(timeout=0.2)
        stop.wait(2)


def main():
    url = f'ws://{IPv4Address(sys.argv[1])}:9090'
    # 先停止接收线程和回调，再关闭 ROS 上下文，避免发布期间被 SIGTERM 打断。
    stop = Event()
    rclpy.init(args=[sys.argv[0], *sys.argv[2:]], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    node = SectorReader()
    publisher = node.create_publisher(LaserScan, '/scan_raw', qos_profile_sensor_data)
    worker = Thread(target=receive, args=(url, publisher, node.get_logger(), stop))
    worker.start()
    try:
        while not stop.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop.set()
        worker.join()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
