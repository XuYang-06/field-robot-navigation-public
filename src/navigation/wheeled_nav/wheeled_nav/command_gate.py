"""ROS adapter for the wheelbase command policy; never opens a serial port."""
import json
import math
import time

from .gate_policy import GatePolicy


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool, Int8, String
    from std_srvs.srv import Trigger

    class WheeledCommandGate(Node):
        def __init__(self):
            super().__init__('wheeled_command_gate')
            defaults = {'enable_motion': False, 'bridge_dry_run': True,
                        'max_speed': 1.40, 'max_yaw_rate': 1.00,
                        'expected_final_subscribers': 2}
            for key, value in defaults.items():
                self.declare_parameter(key, value)
            self.enabled = self.get_parameter('enable_motion').value
            self.policy = GatePolicy(self.get_parameter('max_speed').value,
                                     self.get_parameter('max_yaw_rate').value,
                                     self.get_parameter('bridge_dry_run').value,
                                     self.get_parameter('expected_final_subscribers').value,
                                     check_bridge_capacity=self.enabled)
            self.qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.VOLATILE)
            self.preview = self.create_publisher(TwistStamped, '/wheeled_nav/cmd_vel_checked', self.qos)
            self.final = (self.create_publisher(TwistStamped, '/wheeled_nav/cmd_vel', self.qos)
                          if self.enabled else None)
            self.status = self.create_publisher(String, '/wheeled_nav/gate_status', self.qos)
            self.create_subscription(TwistStamped, '/wheeled_nav/cmd_vel_raw', self.command, self.qos)
            self.create_subscription(Bool, '/localization_ready',
                                     lambda m: self.policy.observe('ready', time.monotonic(), m.data), 10)
            # Existing optimized adapter and terrain nodes offer reliable QoS;
            # best-effort sensor subscriptions also accept those publishers.
            sensor_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(PointCloud2, '/utlidar/transformed_cloud', self.raw, sensor_qos)
            self.create_subscription(PointCloud2, '/terrain_map', self.terrain, sensor_qos)
            self.create_subscription(Odometry, '/state_estimation', self.odom, sensor_qos)
            self.create_subscription(String, '/rostoc/status', self.bridge, self.qos)
            self.create_subscription(Int8, '/stop', lambda m: self.policy.stop('stop', m.data != 0), 10)
            self.create_subscription(Bool, '/wheeled_nav/emergency_stop',
                                     lambda m: self.policy.stop('emergency', m.data), 10)
            self.create_service(Trigger, '/wheeled_nav/reset_stop_latch', self.reset)
            self.create_timer(0.05, self.tick)
            self.last_status, self.last_status_time = '', 0.0
            self.get_logger().info('Wheel gate: ' + ('final topic enabled' if self.enabled else 'preview only'))

        def ros_time(self):
            return self.get_clock().now().nanoseconds / 1e9

        @staticmethod
        def stamp(message):
            return message.header.stamp.sec + message.header.stamp.nanosec / 1e9

        def command(self, message):
            t = message.twist
            values = (t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z)
            self.policy.accept_command(self.stamp(message), message.header.frame_id,
                                       values, time.monotonic(), self.ros_time())

        def cloud(self, kind, message, frame):
            valid = (message.header.frame_id.lstrip('/') == frame and
                     message.width * message.height > 0 and message.point_step > 0 and
                     message.row_step >= message.width * message.point_step and
                     len(message.data) >= message.row_step * message.height)
            self.policy.observe(kind, time.monotonic(), valid, self.stamp(message), self.ros_time())

        def raw(self, message):
            self.cloud('raw', message, 'body')

        def terrain(self, message):
            self.cloud('terrain', message, 'map')

        def odom(self, message):
            p, q = message.pose.pose.position, message.pose.pose.orientation
            values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            norm = sum(v * v for v in values[3:])
            valid = (message.header.frame_id.lstrip('/') in ('map', 'camera_init') and
                     all(math.isfinite(v) for v in values) and 0.9 < norm < 1.1)
            self.policy.observe('odom', time.monotonic(), valid, self.stamp(message), self.ros_time())

        def bridge(self, message):
            try:
                data = json.loads(message.data)
            except (ValueError, TypeError):
                data = None
            self.policy.bridge(data, time.monotonic())

        def counts(self):
            return {'command_publishers': self.count_publishers('/wheeled_nav/cmd_vel_raw'),
                    'bridge_status_publishers': self.count_publishers('/rostoc/status'),
                    'final_publishers': self.count_publishers('/wheeled_nav/cmd_vel'),
                    'final_subscribers': self.count_subscribers('/wheeled_nav/cmd_vel')}

        def reset(self, request, response):
            response.success, response.message = self.policy.reset(
                time.monotonic(), self.counts(), self.ros_time())
            return response

        def tick(self):
            steady_now = time.monotonic()
            state, values = self.policy.evaluate(steady_now, self.ros_time(), self.counts(), self.enabled)
            output = TwistStamped()
            output.header.stamp = self.get_clock().now().to_msg()
            output.header.frame_id = 'vehicle'
            output.twist.linear.x, output.twist.angular.z = values
            self.preview.publish(output)
            if self.final:
                self.final.publish(output)
            if state != self.last_status or steady_now - self.last_status_time >= 1.0:
                self.status.publish(String(data=json.dumps({'state': state, 'enable_motion': self.enabled,
                    'bridge_dry_run': self.policy.bridge_dry_run, 'linear_x': values[0], 'angular_z': values[1]})))
                self.last_status, self.last_status_time = state, steady_now

    rclpy.init(args=args)
    node = None
    try:
        node = WheeledCommandGate()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if node.final and rclpy.ok():
                stop = TwistStamped()
                stop.header.stamp = node.get_clock().now().to_msg()
                stop.header.frame_id = 'vehicle'
                node.final.publish(stop)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
