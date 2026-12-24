import rclpy
from rclpy.node import Node


class LidarReader(Node):

    def __init__(self):
        super().__init__('lidar_reader')

        self.get_logger().info('Lidar Reader Node Started!')


def main(args=None):
    rclpy.init(args=args)

    node = LidarReader()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
