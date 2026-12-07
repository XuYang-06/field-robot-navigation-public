#!/usr/bin/env python3
"""FAR's complete PCD terrain snapshot and RViz goal UI for live navigation.

Consumes classified static terrain and live terrain in map coordinates. Raw
PCD reflection intensity is never interpreted as obstacle height. This bridge
does not publish Sport commands, synthetic observations or robot odometry.
"""
import math
import time
import importlib.util
from array import array
from pathlib import Path as FilePath
from types import SimpleNamespace

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Empty, String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data


_contract_spec = importlib.util.spec_from_file_location(
    'far_shared_obstacle_contract', FilePath(__file__).resolve().with_name('shared_obstacle_contract.py'))
_contract_module = importlib.util.module_from_spec(_contract_spec)
_contract_spec.loader.exec_module(_contract_module)
SharedObstacleSnapshot = _contract_module.SharedObstacleSnapshot
_visualization_spec = importlib.util.spec_from_file_location(
    'far_navigation_visualization', FilePath(__file__).resolve().with_name('far_navigation_visualization.py'))
_visualization_module = importlib.util.module_from_spec(_visualization_spec)
_visualization_spec.loader.exec_module(_visualization_module)


def array_from_cloud(msg, names):
    fields = {field.name: field for field in msg.fields}
    if any(name not in fields or fields[name].datatype != PointField.FLOAT32 for name in names):
        return np.empty((0, len(names)), np.float32)
    endian = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({'names': names, 'formats': [endian + 'f4'] * len(names),
                      'offsets': [fields[name].offset for name in names],
                      'itemsize': msg.point_step})
    try:
        values = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                            strides=(msg.row_step, msg.point_step))
        points = np.column_stack([values[name].ravel() for name in names]).astype(np.float32)
        return points[np.isfinite(points).all(axis=1)]
    except (ValueError, TypeError):
        return np.empty((0, len(names)), np.float32)


def cloud(points, stamp):
    points = np.ascontiguousarray(points, dtype='<f4')
    msg = PointCloud2()
    msg.header.frame_id, msg.header.stamp = 'map', stamp
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    msg.point_step, msg.row_step = 16, len(points) * 16
    # Foxy's bytes setter validates every byte in Python. An array('B') uses
    # its checked bulk-buffer path and preserves exactly the same wire data.
    msg.is_dense, msg.is_bigendian = True, False
    msg.data = array('B', points.tobytes())
    return msg


def goal_surface(candidates, x, y, sensor_z, height):
    if not len(candidates):
        return None
    distances = np.linalg.norm(candidates[:, :2] - [x, y], axis=1)
    valid = (distances <= .60) & (np.abs(candidates[:, 2] - (sensor_z - height)) <= .30)
    ids = np.flatnonzero(valid)
    return None if not len(ids) else float(candidates[ids[np.argmin(distances[ids])], 2])


class FarRealBridge(Node):
    def __init__(self):
        super().__init__('pcd_far_real_bridge')
        self.height = float(self.declare_parameter('robot_ground_offset', .5).value)
        self.offset_x = float(self.declare_parameter('sensor_offset_x', .22).value)
        self.offset_y = float(self.declare_parameter('sensor_offset_y', 0.).value)
        self.radius = float(self.declare_parameter('planning_radius', .25).value)
        self.external_visualization = bool(self.declare_parameter(
            'visualization.external_process', False).value)
        self.input_reconnect_stale_after = float(self.declare_parameter(
            'input.reconnect_stale_after_sec', 0.).value)
        if not math.isfinite(self.input_reconnect_stale_after) or self.input_reconnect_stale_after < 0.:
            raise ValueError('input.reconnect_stale_after_sec must be finite and nonnegative')
        self.require_shared_obstacles = bool(self.declare_parameter('require_shared_obstacles', False).value)
        shared_topic = self.declare_parameter(
            'shared_obstacles_topic', '/go2_ground_nav/shared_obstacles').value
        shared_max_age = float(self.declare_parameter('shared_obstacles_max_age', .5).value)
        # Odometry/live-terrain receipt limit for snapshots; 0.5 s is the original contract.
        self.input_max_age = float(self.declare_parameter('input.max_age', .5).value)
        # Same rule as the planner: on cells the static PCD layer shows as floor
        # (every static point below live.floor_max_height), a live terrain point
        # must reach live.mapped_floor_min_obstacle_height to enter FAR's
        # snapshot. 0 disables. Shared raw obstacles are not filtered.
        self.live_floor_max_height = float(self.declare_parameter('live.floor_max_height', .10).value)
        self.live_floor_min_obstacle = float(self.declare_parameter(
            'live.mapped_floor_min_obstacle_height', 0.).value)
        self.static_floor_keys = np.empty(0, np.int64)
        self.live_floor_dropped = 0
        if not math.isfinite(self.input_max_age) or not .3 <= self.input_max_age <= 1.:
            raise ValueError('input.max_age must be within [0.3, 1.0] s')
        self.shared_obstacles = SharedObstacleSnapshot(shared_max_age)
        self.shared_callback_time = 0.
        self.shared_incoming_stamp_ns = 0
        self.shared_incoming_age_at_callback = float('inf')
        self.shared_incoming_height = self.shared_incoming_points = -1
        defaults = {'ready_topic': '/localization_ready', 'odom_topic': '/state_estimation',
                    'scan_topic': '/registered_scan', 'terrain_topic': '/terrain_map',
                    'terrain_snapshot_topic': '/far_real/terrain_snapshot',
                    'goal_input_topic': '/go2_ground_nav/clicked_goal',
                    'goal_output_topic': '/goal_point'}
        topics = {name: self.declare_parameter(name, value).value for name, value in defaults.items()}
        self.static = np.empty((0, 4), np.float32)
        self.live = np.empty((0, 4), np.float32)
        self.candidates = np.empty((0, 3), np.float32)
        self.static_time = self.live_time = self.odom_time = self.ready_time = 0.
        self.ready, self.pose_z, self.accepted_goal = False, 0., None
        self.goal_display_state, self.scene_state = '', ''
        self.reset_until = 0.
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.terrain_pub = self.create_publisher(PointCloud2, topics['terrain_snapshot_topic'], 1)
        self.goal_pub = self.create_publisher(PointStamped, topics['goal_output_topic'], 10)
        self.reset_graph_pub = self.create_publisher(Empty, '/reset_visibility_graph', 10)
        self.reset_control_pub = self.create_publisher(Empty, '/go2_ground_nav/reset_navigation', 10)
        self.status_pub = self.create_publisher(String, '/go2_ground_nav/goal_click_status', retained)
        self.scene_status_pub = self.create_publisher(String, '/far_real/scene_status', retained)
        self.goal_marker_pub = self.create_publisher(MarkerArray, '/far_real/goal_markers', retained)
        self.visualization = None
        if not self.external_visualization:
            self.robot_marker_pub = self.create_publisher(MarkerArray, '/far_real/robot_markers', retained)
            self.grid_marker_pub = self.create_publisher(MarkerArray, '/far_real/grid_markers', retained)
            self.path_pub = self.create_publisher(Path, '/far_real/trajectory', retained)
            messages = SimpleNamespace(Point=Point, PoseStamped=PoseStamped, Path=Path,
                                       Marker=Marker, MarkerArray=MarkerArray)
            self.visualization = _visualization_module.FarNavigationVisualization(
                messages, self.height, self.offset_x, self.offset_y, self.radius,
                self.path_pub.publish, self.robot_marker_pub.publish, self.grid_marker_pub.publish)
        self.subs = [
            self.create_subscription(PointCloud2, '/far_pcd_terrain_adapter/terrain_cloud', self.on_static, retained),
            self.create_subscription(PointCloud2, '/far_pcd_terrain_adapter/surface_candidates_debug', self.on_candidates, retained),
            self.create_subscription(PointCloud2, topics['terrain_topic'], self.on_live, qos_profile_sensor_data),
            self.create_subscription(Odometry, topics['odom_topic'], self.on_odom, qos_profile_sensor_data),
            self.create_subscription(Bool, topics['ready_topic'], self.on_ready, 10),
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_reset, 10),
            self.create_subscription(PointStamped, topics['goal_input_topic'], self.on_goal, 10),
            self.create_subscription(String, '/far_planner/status', self.on_far_status, retained),
        ]
        if self.visualization is not None:
            self.subs.append(self.create_subscription(OccupancyGrid, '/go2_ground_nav/grid', self.on_grid, 1))
        subscription_time = time.monotonic()
        self.reconnect_inputs = {
            'static': {'index': 0, 'topic': '/far_pcd_terrain_adapter/terrain_cloud',
                       'callback': self.on_static, 'qos': retained, 'last_attempt': subscription_time},
            'live': {'index': 2, 'topic': topics['terrain_topic'],
                     'callback': self.on_live, 'qos': qos_profile_sensor_data,
                     'last_attempt': subscription_time},
        }
        if self.require_shared_obstacles:
            self.subs.append(self.create_subscription(
                PointCloud2, shared_topic, self.on_shared_obstacles,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.VOLATILE)))
        self.create_timer(.2, self.tick)

    def reconnect_stale_inputs(self, now):
        threshold = self.input_reconnect_stale_after
        if threshold <= 0. or not self.ready or now - self.ready_time > .75:
            return
        for name, settings in self.reconnect_inputs.items():
            receipt_age = now - getattr(self, name + '_time')
            retry_age = now - settings['last_attempt']
            if receipt_age <= threshold or retry_age < threshold:
                continue
            # A stalled DDS reader may miss a live publisher while independent
            # readers continue receiving. Recreate only that reader, with the
            # same QoS. Do not renew receipt times or promote cached data: only
            # a normal valid-frame callback can restore input freshness.
            settings['last_attempt'] = now
            index = settings['index']
            if self.subs[index] is not None:
                self.destroy_subscription(self.subs[index])
                self.subs[index] = None
            self.get_logger().warning(
                'Reconnecting stale %s input topic=%s receipt_age=%.3f retry_age=%.3f' %
                (name, settings['topic'], receipt_age, retry_age))
            try:
                self.subs[index] = self.create_subscription(
                    PointCloud2, settings['topic'], settings['callback'], settings['qos'])
            except Exception as error:
                # Keep the input stale, and retry after the configured period.
                self.get_logger().error('Failed to reconnect %s input: %s' % (name, error))

    def publish_unhealthy_snapshot(self):
        if self.require_shared_obstacles:
            message = cloud(np.empty((0, 4), np.float32), self.get_clock().now().to_msg())
            # The opt-in FAR input contract uses an atomic invalid heartbeat;
            # this must never be interpreted as an observation of free space.
            message.height = 0
            self.terrain_pub.publish(message)

    def on_shared_obstacles(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        steady_now = time.monotonic()
        # Transport diagnostics cover every callback, including rejected input.
        # The contract still owns acceptance and its accepted-source timestamps.
        self.shared_callback_time = steady_now
        self.shared_incoming_stamp_ns = (
            int(msg.header.stamp.sec) * 1000000000 + int(msg.header.stamp.nanosec))
        self.shared_incoming_age_at_callback = (
            (now_ns - self.shared_incoming_stamp_ns) * 1e-9
            if self.shared_incoming_stamp_ns > 0 else float('inf'))
        self.shared_incoming_height, self.shared_incoming_points = int(msg.height), int(msg.width)
        if not self.shared_obstacles.observe(
                msg, now_ns, steady_now):
            self.publish_unhealthy_snapshot()

    def on_static(self, msg):
        if msg.header.frame_id.lstrip('/') != 'map':
            return
        key = bytes(msg.data)
        if key != getattr(self, 'static_key', None):
            self.static_key = key
            points = array_from_cloud(msg, ('x', 'y', 'z', 'intensity'))
            if len(points):
                _, ids = np.unique(np.floor(points[:, :3] / .10).astype(np.int32), axis=0, return_index=True)
                points = points[ids]
            self.static = points
            if len(points):
                keys = self.cell_keys(points)
                tall = np.unique(keys[points[:, 3] >= self.live_floor_max_height])
                self.static_floor_keys = np.setdiff1d(np.unique(keys), tall)
        self.static_time = time.monotonic()

    def on_candidates(self, msg):
        if msg.header.frame_id.lstrip('/') == 'map':
            self.candidates = array_from_cloud(msg, ('x', 'y', 'z'))

    @staticmethod
    def cell_keys(points):
        cells = np.floor(points[:, :2] / .10).astype(np.int64)
        return cells[:, 0] * 1000003 + cells[:, 1]

    def on_live(self, msg):
        if msg.header.frame_id.lstrip('/') == 'map':
            live = array_from_cloud(msg, ('x', 'y', 'z', 'intensity'))
            if self.live_floor_min_obstacle > 0. and len(live) and len(self.static_floor_keys):
                noise = (live[:, 3] < self.live_floor_min_obstacle) & np.isin(
                    self.cell_keys(live), self.static_floor_keys)
                self.live_floor_dropped += int(noise.sum())
                live = live[~noise]
            self.live = live
            self.live_time = time.monotonic()

    def on_ready(self, msg):
        self.ready, self.ready_time = msg.data, time.monotonic()
        if not self.ready:
            self.publish_unhealthy_snapshot()

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if msg.header.frame_id.lstrip('/') != 'map' or not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        now = time.monotonic()
        self.pose_z, self.odom_time = p.z, now
        # Navigation freshness updates remain in this callback. Rendering can
        # run in another process without starving the complete-snapshot timer.
        if self.visualization is not None:
            self.visualization.on_odometry(msg, now)

    def on_reset(self, msg):
        self.shared_obstacles.reset(self.get_clock().now().nanoseconds)
        self.publish_unhealthy_snapshot()
        self.accepted_goal, self.goal_display_state = None, ''
        self.goal_marker_pub.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        if self.visualization is not None:
            self.visualization.reset(self.get_clock().now().to_msg())
        self.reset_control_pub.publish(Empty())
        self.reset_graph_pub.publish(Empty())
        self.reset_until = time.monotonic() + 1.

    def report(self, status):
        self.status_pub.publish(String(data=status))
        self.get_logger().info(status)

    def on_goal(self, msg):
        now = time.monotonic()
        if msg.header.frame_id.lstrip('/') != 'map' or not all(math.isfinite(v) for v in (msg.point.x, msg.point.y)):
            self.report('REJECTED_INVALID_MAP_GOAL')
            return
        if not self.ready or now - self.ready_time > .75 or now - self.odom_time > self.input_max_age or now < self.reset_until:
            self.report('REJECTED_NO_FRESH_MAP_LOCALIZATION')
            return
        if not len(self.static) or now - self.static_time > 1. or now - self.live_time > self.input_max_age:
            self.report('REJECTED_WAIT_PCD_AND_LIVE_TERRAIN')
            return
        if self.require_shared_obstacles and not self.shared_obstacles.healthy(
                self.get_clock().now().nanoseconds, now):
            self.report('REJECTED_WAIT_SHARED_OBSTACLES')
            return
        if self.require_shared_obstacles and self.goal_pub.get_subscription_count() == 0:
            # A volatile DDS goal cannot be delivered before discovery. Do not
            # tell the operator it was accepted when no FAR reader exists yet.
            self.report('REJECTED_WAIT_FAR_GOAL_SUBSCRIBER')
            return
        z = goal_surface(self.candidates, msg.point.x, msg.point.y, self.pose_z, self.height)
        if z is None:
            self.report('REJECTED_NO_SUPPORTED_GOAL_SURFACE_WITHIN_0.60M')
            return
        goal = PointStamped()
        goal.header.frame_id, goal.header.stamp = 'map', self.get_clock().now().to_msg()
        goal.point.x, goal.point.y, goal.point.z = float(msg.point.x), float(msg.point.y), z + self.height
        self.accepted_goal = goal
        self.show_goal('ACCEPTED / SEARCHING')
        self.reset_control_pub.publish(Empty())
        self.goal_pub.publish(goal)
        self.report('ACCEPTED_FAR_GOAL x=%.3f y=%.3f z=%.3f' % (goal.point.x, goal.point.y, goal.point.z))

    def on_far_status(self, msg):
        if self.accepted_goal is None:
            return
        stamp = self.accepted_goal.header.stamp
        if 'goal_stamp_ns=' + str(stamp.sec * 1000000000 + stamp.nanosec) not in msg.data.split():
            return
        state = msg.data.split()[0]
        label = {'PATH_OK': 'ACCEPTED / ROUTE READY', 'NO_PATH_RETRYING': 'ACCEPTED / REPLANNING', 'GOAL_REACHED': 'REACHED'}.get(state)
        if label and label != self.goal_display_state:
            self.show_goal(label)

    def show_goal(self, state):
        self.goal_display_state = state
        goal = self.accepted_goal
        marker = Marker(header=goal.header, ns='accepted_far_goal', id=0, type=Marker.CYLINDER, action=Marker.ADD)
        marker.pose.position.x, marker.pose.position.y = goal.point.x, goal.point.y
        marker.pose.position.z = goal.point.z - self.height + .08
        marker.pose.orientation.w = 1.
        marker.scale.x = marker.scale.y = .24
        marker.scale.z = .12
        waiting = state in ('ACCEPTED / SEARCHING', 'ACCEPTED / REPLANNING')
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = ((1., .65, .10, .95) if waiting else (.20, 1., .45, .95))
        label = Marker(header=goal.header, ns='accepted_far_goal', id=1, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        label.pose.position.x, label.pose.position.y = goal.point.x, goal.point.y
        label.pose.position.z = marker.pose.position.z + .55
        label.pose.orientation.w, label.scale.z, label.color = 1., .14, marker.color
        label.text = 'GOAL (%.2f, %.2f)\n%s' % (goal.point.x, goal.point.y, state)
        self.goal_marker_pub.publish(MarkerArray(markers=[marker, label]))

    def on_grid(self, msg):
        if self.visualization is not None:
            self.visualization.on_grid(msg, time.monotonic())

    def tick(self):
        now = time.monotonic()
        self.reconnect_stale_inputs(now)
        healthy = (self.ready and now - self.ready_time <= .75 and now - self.odom_time <= self.input_max_age
                   and len(self.static) and now - self.static_time <= 1.
                   and now - self.live_time <= self.input_max_age)
        shared_healthy = (not self.require_shared_obstacles or self.shared_obstacles.healthy(
            self.get_clock().now().nanoseconds, now))
        if healthy and shared_healthy:
            # Snapshot-mode FAR clears its grid on every input. Keep the complete
            # supported PCD layer present alongside current real terrain returns.
            layers = (self.static, self.live, self.shared_obstacles.points) if self.require_shared_obstacles else (
                self.static, self.live)
            self.terrain_pub.publish(cloud(np.concatenate(layers), self.get_clock().now().to_msg()))
            state = 'REAL_PCD_LIVE_SNAPSHOT static=%d live=%d' % (len(self.static), len(self.live))
            if self.require_shared_obstacles:
                state += ' shared_raw=%d' % len(self.shared_obstacles.points)
            if self.live_floor_min_obstacle > 0.:
                state += ' live_floor_noise_dropped=%d' % self.live_floor_dropped
        else:
            self.publish_unhealthy_snapshot()
            state = ('WAIT_FRESH_SHARED_OBSTACLES reason=' + self.shared_obstacles.reason
                     if healthy and not shared_healthy else
                     'WAIT_FRESH_LOCALIZATION_PCD_AND_LIVE_TERRAIN')
            if healthy and not shared_healthy:
                now_ns = self.get_clock().now().nanoseconds
                incoming_age = ((now_ns - self.shared_incoming_stamp_ns) * 1e-9
                                if self.shared_incoming_stamp_ns > 0 else float('inf'))
                source_age = ((now_ns - self.shared_obstacles.source_stamp_ns) * 1e-9
                              if self.shared_obstacles.source_stamp_ns > 0 else float('inf'))
                callback_age = (now - self.shared_callback_time
                                if self.shared_callback_time > 0 else float('inf'))
                state += (' shared_callback_age=%.3f shared_incoming_header_age=%.3f'
                          ' shared_incoming_age_at_callback=%.3f'
                          ' shared_incoming_height=%d shared_incoming_points=%d'
                          ' shared_contract_source_age=%.3f shared_contract_receipt_age=%.3f'
                          ' shared_contract_valid=%d') % (
                              callback_age, incoming_age, self.shared_incoming_age_at_callback,
                              self.shared_incoming_height, self.shared_incoming_points,
                              source_age, now - self.shared_obstacles.received_at,
                              self.shared_obstacles.valid)
            if not healthy:
                # Report the exact callback-receipt gates used above. Topic
                # rates seen by another subscriber cannot identify which input
                # this single-threaded bridge has actually processed recently.
                state += (' ready=%d ready_age=%.3f odom_age=%.3f'
                          ' static_age=%.3f static_points=%d'
                          ' live_age=%.3f live_points=%d') % (
                              self.ready, now - self.ready_time, now - self.odom_time,
                              now - self.static_time, len(self.static),
                              now - self.live_time, len(self.live))
        self.scene_status_pub.publish(String(data=state))


def main():
    rclpy.init()
    node = FarRealBridge()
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
