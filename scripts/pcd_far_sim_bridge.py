#!/usr/bin/env python3
"""Complete known-scene input and goal lifecycle for PRIVATE FAR simulation.

This is NOT a real LiDAR bridge: FAR receives the supported PCD layer plus the
current editable objects as a complete snapshot, while local collision control
still receives the simulator's radius-limited observations. No A* route is
generated here. Missing regions in the PCD are not invented as ground.
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Empty, String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from pcd_navigation_interactive_sim import array_from_cloud, cloud, require_isolation


class FarSimulationBridge(Node):
    def __init__(self):
        super().__init__('pcd_far_sim_bridge')
        require_isolation()
        self.height = float(self.declare_parameter('robot_ground_offset', .5).value)
        self.static = np.empty((0, 4), np.float32)
        self.objects = np.empty((0, 4), np.float32)
        self.candidates = np.empty((0, 3), np.float32)
        self.static_time = self.objects_time = self.odom_time = self.ready_time = 0.
        self.ready = False
        self.pose_z = 0.
        self.reset_until = 0.
        self.accepted_goal = None
        self.goal_display_state = ''
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.terrain_pub = self.create_publisher(PointCloud2, '/far_sim/terrain_snapshot', 1)
        self.goal_pub = self.create_publisher(PointStamped, '/goal_point', 10)
        self.reset_graph_pub = self.create_publisher(Empty, '/reset_visibility_graph', 10)
        self.reset_control_pub = self.create_publisher(Empty, '/go2_ground_nav/reset_navigation', 10)
        self.status_pub = self.create_publisher(String, '/go2_ground_nav/goal_click_status', retained)
        self.scene_status_pub = self.create_publisher(String, '/far_sim/scene_status', retained)
        self.goal_marker_pub = self.create_publisher(MarkerArray, '/far_sim/goal_markers', retained)
        self.subs = [
            self.create_subscription(PointCloud2, '/far_pcd_terrain_adapter/terrain_cloud', self.on_static, retained),
            self.create_subscription(PointCloud2, '/far_pcd_terrain_adapter/surface_candidates_debug', self.on_candidates, retained),
            self.create_subscription(PointCloud2, '/simulation/obstacle_cloud', self.on_objects, qos_profile_sensor_data),
            self.create_subscription(Odometry, '/state_estimation', self.on_odom, qos_profile_sensor_data),
            self.create_subscription(Bool, '/localization_ready', self.on_ready, 10),
            self.create_subscription(Empty, '/simulation/pose_reset', self.on_reset, 10),
            self.create_subscription(PointStamped, '/go2_ground_nav/clicked_goal', self.on_goal, 10),
            self.create_subscription(String, '/far_planner/status', self.on_far_status, retained),
        ]
        self.create_timer(.2, self.tick)

    def on_static(self, msg):
        if msg.header.frame_id.lstrip('/') != 'map':
            return
        # Fixed PCD geometry need not be voxelized 5 times a second. The source
        # stamp changes on heartbeat, so compare bytes rather than the stamp.
        key = bytes(msg.data)
        if key != getattr(self, 'static_key', None):
            self.static_key = key
            points = array_from_cloud(msg, ('x', 'y', 'z', 'intensity'))
            if len(points):
                _, indices = np.unique(np.floor(points[:, :3] / .10).astype(np.int32),
                                       axis=0, return_index=True)
                points = points[indices]
            self.static = points
        self.static_time = time.monotonic()

    def on_candidates(self, msg):
        if msg.header.frame_id.lstrip('/') == 'map':
            self.candidates = array_from_cloud(msg, ('x', 'y', 'z'))

    def on_objects(self, msg):
        if msg.header.frame_id.lstrip('/') == 'map':
            self.objects = array_from_cloud(msg, ('x', 'y', 'z', 'intensity'))
            self.objects_time = time.monotonic()

    def on_odom(self, msg):
        if msg.header.frame_id.lstrip('/') == 'map' and math.isfinite(msg.pose.pose.position.z):
            self.pose_z = msg.pose.pose.position.z
            self.odom_time = time.monotonic()

    def on_ready(self, msg):
        self.ready, self.ready_time = msg.data, time.monotonic()

    def on_reset(self, msg):
        self.accepted_goal = None
        self.goal_display_state = ''
        self.goal_marker_pub.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        self.reset_control_pub.publish(Empty())
        self.reset_graph_pub.publish(Empty())
        self.reset_until = time.monotonic() + 1.

    def report(self, status):
        self.status_pub.publish(String(data=status))
        self.get_logger().info(status)

    def on_goal(self, msg):
        now = time.monotonic()
        if (msg.header.frame_id.lstrip('/') != 'map' or
                not all(math.isfinite(v) for v in (msg.point.x, msg.point.y))):
            self.report('REJECTED_INVALID_MAP_GOAL')
            return
        if (not self.ready or now - self.ready_time > .75 or now - self.odom_time > .5 or
                now < self.reset_until):
            self.report('REJECTED_NO_FRESH_MAP_LOCALIZATION_OR_RESETTING')
            return
        if not len(self.candidates) or not len(self.static) or now - self.static_time > 1.:
            self.report('REJECTED_WAIT_PCD_GROUND')
            return
        xy = self.candidates[:, :2] - [msg.point.x, msg.point.y]
        distance = np.linalg.norm(xy, axis=1)
        mask = (distance <= .60) & (np.abs(self.candidates[:, 2] - (self.pose_z - self.height)) <= .30)
        if not mask.any():
            self.report('REJECTED_NO_SUPPORTED_GOAL_SURFACE_WITHIN_0.60M')
            return
        ids = np.flatnonzero(mask)
        chosen = ids[np.argmin(distance[ids])]
        goal = PointStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.point.x, goal.point.y = float(msg.point.x), float(msg.point.y)
        goal.point.z = float(self.candidates[chosen, 2]) + self.height
        self.accepted_goal = goal
        self.show_goal('ACCEPTED / SEARCHING')
        # No global connectivity/inflation gate here: FAR owns route search and
        # goal adjustment. A new click always replaces the previous task.
        self.reset_control_pub.publish(Empty())
        self.goal_pub.publish(goal)
        self.report('ACCEPTED_FAR_GOAL x=%.3f y=%.3f z=%.3f' %
                    (goal.point.x, goal.point.y, goal.point.z))

    def on_far_status(self, msg):
        if self.accepted_goal is None:
            return
        stamp = self.accepted_goal.header.stamp
        expected = 'goal_stamp_ns=' + str(stamp.sec * 1000000000 + stamp.nanosec)
        # A late status from the previous click must not recolor the new goal.
        if expected not in msg.data.split():
            return
        state = msg.data.split()[0]
        label = {'PATH_OK': 'ACCEPTED / ROUTE READY',
                 'NO_PATH_RETRYING': 'ACCEPTED / REPLANNING',
                 'GOAL_REACHED': 'REACHED'}.get(state)
        if label and label != self.goal_display_state:
            self.show_goal(label)

    def show_goal(self, state):
        self.goal_display_state = state
        goal = self.accepted_goal
        marker = Marker(header=goal.header, ns='accepted_far_goal', id=0,
                        type=Marker.CYLINDER, action=Marker.ADD)
        marker.pose.position.x, marker.pose.position.y = goal.point.x, goal.point.y
        marker.pose.position.z = goal.point.z - self.height + .08
        marker.pose.orientation.w = 1.
        marker.scale.x = marker.scale.y = .24
        marker.scale.z = .12
        waiting = state in ('ACCEPTED / SEARCHING', 'ACCEPTED / REPLANNING')
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = (
            (1., .65, .10, .95) if waiting else (.20, 1., .45, .95))
        label = Marker(header=goal.header, ns='accepted_far_goal', id=1,
                       type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        label.pose.position.x, label.pose.position.y = goal.point.x, goal.point.y
        label.pose.position.z = marker.pose.position.z + .55
        label.pose.orientation.w, label.scale.z = 1., .14
        label.color = marker.color
        label.text = 'GOAL (%.2f, %.2f)\n%s' % (goal.point.x, goal.point.y, state)
        self.goal_marker_pub.publish(MarkerArray(markers=[marker, label]))

    def tick(self):
        if self.count_publishers('/api/sport/request'):
            raise RuntimeError('Real Sport publisher found in FAR simulation domain')
        now = time.monotonic()
        if not len(self.static) or now - self.static_time > 1. or now - self.objects_time > .5:
            self.scene_status_pub.publish(String(data='WAIT_COMPLETE_SCENE'))
            return
        points = np.concatenate((self.static, self.objects))
        self.terrain_pub.publish(cloud('map', points, self.get_clock().now().to_msg()))
        self.scene_status_pub.publish(String(data='KNOWN_PCD_SNAPSHOT static=%d dynamic=%d; local_sensor_radius_unchanged' %
                                             (len(self.static), len(self.objects))))


def main():
    require_isolation()
    rclpy.init()
    node = FarSimulationBridge()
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
