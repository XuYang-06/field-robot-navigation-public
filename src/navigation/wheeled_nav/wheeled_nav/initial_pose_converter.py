"""Wheel RViz base-center initial poses to the legacy sensor-pose input."""
import copy
import math

from .initial_pose_geometry import base_to_sensor_pose


BASE_INITIAL_POSE_TOPIC = '/wheeled_nav/initialpose_base'
SENSOR_INITIAL_POSE_TOPIC = '/initialpose'


def convert_initial_pose(message, offset_x, offset_y):
    """Copy one map-frame event; never mutate it or refresh its timestamp."""
    if message.header.frame_id not in ('map', '/map'):
        raise ValueError('Base initial pose frame_id must be map; set RViz Fixed Frame to map')
    position, quaternion = message.pose.pose.position, message.pose.pose.orientation
    xyz, xyzw, covariance = base_to_sensor_pose(
        (position.x, position.y, position.z),
        (quaternion.x, quaternion.y, quaternion.z, quaternion.w),
        message.pose.covariance, offset_x, offset_y)
    converted = copy.deepcopy(message)
    converted.header.frame_id = 'map'
    converted.pose.pose.position.x, converted.pose.pose.position.y, converted.pose.pose.position.z = xyz
    (converted.pose.pose.orientation.x, converted.pose.pose.orientation.y,
     converted.pose.pose.orientation.z, converted.pose.pose.orientation.w) = xyzw
    converted.pose.covariance = covariance
    return converted


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import PoseWithCovarianceStamped

    class WheeledInitialPoseConverter(Node):
        def __init__(self):
            super().__init__('wheeled_initial_pose_converter')
            # Invalid defaults prevent a standalone invocation silently using
            # a zero lever arm instead of the validated wheel profile.
            self.offset_x = float(self.declare_parameter('sensor_offset_x', math.nan).value)
            self.offset_y = float(self.declare_parameter('sensor_offset_y', math.nan).value)
            if not all(math.isfinite(value) for value in (self.offset_x, self.offset_y)):
                raise ValueError('Finite sensor_offset_x/y from wheeled_config are required')
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            self.publisher = self.create_publisher(
                PoseWithCovarianceStamped, SENSOR_INITIAL_POSE_TOPIC, qos)
            self.subscription = self.create_subscription(
                PoseWithCovarianceStamped, BASE_INITIAL_POSE_TOPIC, self.convert, qos)
            self.get_logger().info('Wheel RViz base-center XY -> sensor initial pose; '
                'offset=(%.5f, %.5f), z unchanged' % (self.offset_x, self.offset_y))

        def convert(self, message):
            try:
                converted = convert_initial_pose(message, self.offset_x, self.offset_y)
            except ValueError as error:
                self.get_logger().warning('Rejected wheel base initial pose: ' + str(error))
                return
            self.publisher.publish(converted)

    rclpy.init(args=args)
    node = None
    try:
        node = WheeledInitialPoseConverter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
