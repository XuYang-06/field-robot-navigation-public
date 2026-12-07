#!/usr/bin/env python3
"""Read-only RViz rendering in a process separate from FAR terrain snapshots."""
import importlib.util
import time
from pathlib import Path as FilePath
from types import SimpleNamespace

import rclpy
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data


_spec = importlib.util.spec_from_file_location(
    'far_navigation_visualization', FilePath(__file__).resolve().with_name('far_navigation_visualization.py'))
_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_module)


class FarRealVisualizer(Node):
    def __init__(self):
        super().__init__('pcd_far_real_visualizer')
        height = float(self.declare_parameter('robot_ground_offset', .5).value)
        offset_x = float(self.declare_parameter('sensor_offset_x', .22).value)
        offset_y = float(self.declare_parameter('sensor_offset_y', 0.).value)
        radius = float(self.declare_parameter('planning_radius', .25).value)
        odom_topic = self.declare_parameter('odom_topic', '/state_estimation').value
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, '/far_real/trajectory', retained)
        self.robot_pub = self.create_publisher(MarkerArray, '/far_real/robot_markers', retained)
        self.grid_pub = self.create_publisher(MarkerArray, '/far_real/grid_markers', retained)
        messages = SimpleNamespace(Point=Point, PoseStamped=PoseStamped, Path=Path,
                                   Marker=Marker, MarkerArray=MarkerArray)
        self.visualization = _module.FarNavigationVisualization(
            messages, height, offset_x, offset_y, radius,
            self.path_pub.publish, self.robot_pub.publish, self.grid_pub.publish)
        self.subscriptions_ = [
            self.create_subscription(Odometry, odom_topic,
                lambda msg: self.visualization.on_odometry(msg, time.monotonic()), qos_profile_sensor_data),
            self.create_subscription(OccupancyGrid, '/go2_ground_nav/grid',
                lambda msg: self.visualization.on_grid(msg, time.monotonic()), 1),
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                lambda msg: self.visualization.reset(self.get_clock().now().to_msg()), 10),
        ]


def main():
    rclpy.init()
    node = FarRealVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
