import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class LidarReader(Node):

    def __init__(self):
        super().__init__('lidar_reader')
        self.subscription = self.create_subscription(LaserScan,'/scan_raw',self.lidar_callback,10)
        self.get_logger().info('Lidar Reader Node Started!')

    def lidar_callback(self, msg):
        self.get_logger().info(f'Received {len(msg.ranges)} lidar measurements')


def main(args=None):
    rclpy.init(args=args)
    node = LidarReader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()