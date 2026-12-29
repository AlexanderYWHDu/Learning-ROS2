"""ROS inputs for localized delivery. No absolute world pose as a map fix."""
import math

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Empty
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from drift_model import advance
from hybrid import Pose, center, rear
from pursuit import WHEELBASE
from pose_fusion import PoseFusion


class Localizer:
    def __init__(self, node, planar):
        self.node, self.planar = node, planar
        self.tf = TransformBroadcaster(node)
        self.static = StaticTransformBroadcaster(node)
        axle = TransformStamped()
        axle.header.frame_id, axle.child_frame_id = 'rear_axle', 'base_link'
        axle.transform.translation.x = WHEELBASE / 2
        axle.transform.rotation.w = 1.
        self.static.sendTransform(axle)
        self.initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.force = node.create_client(Empty, '/request_nomotion_update')
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.fix,
                                 qos_profile_sensor_data)
        self.fusion = PoseFusion()
        self.odom = (0., 0., 0.)
        self.previous = None
        self.seeded = self.requested = -math.inf
        self.request = None

    def fix(self, msg):
        if msg.header.frame_id != 'map':
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if stamp < self.seeded or self.seeded == -math.inf:
            return
        cov = msg.pose.covariance
        self.fusion.correct(stamp, self.planar(msg.pose.pose), (cov[0], cov[7], cov[35]))

    def seed(self, t, stamp):
        # Fixed pickup prior with deliberate position and heading errors.
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        initial.header.stamp = stamp
        p = initial.pose.pose
        p.position.x, p.position.y, _ = rear(Pose(-1.14, .62, .04))
        p.orientation.z, p.orientation.w = math.sin(.02), math.cos(.02)
        initial.pose.covariance[0] = initial.pose.covariance[7] = .055**2
        initial.pose.covariance[35] = .08**2
        self.initial.publish(initial)
        self.seeded = t
        self.node.get_logger().info('AMCL pickup prior sent')

    def update(self, t, stamp, world):
        axle = rear(world)
        if self.previous is not None:
            # Simulate a relative motion sensor from increments, including scale and yaw drift.
            self.odom = advance(self.previous, axle, self.odom, 1.01, math.radians(.5))
        self.previous = axle
        self.fusion.push(t, self.odom)
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id, transform.child_frame_id = 'odom', 'rear_axle'
        x, y, yaw = self.odom
        transform.transform.translation.x, transform.transform.translation.y = x, y
        q = transform.transform.rotation
        q.z, q.w = math.sin(yaw/2), math.cos(yaw/2)
        self.tf.sendTransform(transform)

        if self.force.service_is_ready():
            if not self.fusion.count and t-self.seeded > 3 and self.initial.get_subscription_count():
                self.seed(t, stamp)
            last = self.fusion.anchor[0] if self.fusion.anchor else -math.inf
            if t-last > .32 and t-self.requested > .25 and (not self.request or self.request.done()):
                self.request = self.force.call_async(Empty.Request())
                self.requested = t
        estimate = self.fusion.current()
        return center(Pose(*estimate)) if estimate is not None else None
