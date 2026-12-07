#!/usr/bin/env python3
"""ROS 2 adapter for differential-drive Hybrid A* path tracking."""
import json
import math
import time

import rclpy
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import GridCells, OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, Empty, String, UInt64MultiArray

from follower_core import FollowerConfig, GridMap, HybridFollower


def yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class HybridFollowerNode(Node):
    def __init__(self):
        super().__init__('hybrid_follower')
        defaults = FollowerConfig()
        aliases = {'yaw_ratio_left': 'measured_yaw_ratio_left',
                   'yaw_ratio_right': 'measured_yaw_ratio_right'}
        values = {name: float(self.declare_parameter(aliases.get(name, name), value).value)
                  for name, value in vars(defaults).items()}
        self.core = HybridFollower(FollowerConfig(**values))
        self.offset_x = float(self.declare_parameter('sensor_offset_x', 0.30).value)
        self.offset_y = float(self.declare_parameter('sensor_offset_y', 0.20).value)
        self.odom_timeout = float(self.declare_parameter('odom_timeout', 0.8).value)
        self.allow_unknown = bool(self.declare_parameter('allow_unknown', False).value)
        self.rate = float(self.declare_parameter('control_rate', 30.0).value)
        if (not all(math.isfinite(v) for v in (self.offset_x, self.offset_y, self.odom_timeout, self.rate)) or
                self.odom_timeout <= 0.0 or self.rate <= 0.0):
            raise ValueError('invalid follower input parameters')
        self.pose = self.costmap = None
        self.pending_grids, self.pending_obstacles = {}, {}
        self.map_stamp_ns = 0
        self.ready = False
        self.odom_received = self.odom_stamp = 0.0
        self.last_tick = time.monotonic()
        self.last_replan = self.last_status_time = 0.0
        self.last_status = ''
        self.last_phase = ''
        self.reset_stamp_ns = 0
        self.integration_goal_stamp_ns = 0
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.command_pub = self.create_publisher(TwistStamped, '/wheeled_nav/cmd_vel_raw', 2)
        self.status_pub = self.create_publisher(String, '/hybrid_astar/tracking_status', 5)
        self.replan_pub = self.create_publisher(Empty, '/hybrid_astar/replan', 2)
        self.maneuver_pub = self.create_publisher(UInt64MultiArray, '/hybrid_astar/active_maneuver', 2)
        self.create_subscription(Path, '/hybrid_astar/path', self.on_path, retained)
        self.create_subscription(OccupancyGrid, '/hybrid_astar/costmap', self.on_grid, retained)
        self.create_subscription(GridCells, '/hybrid_astar/collision_obstacles', self.on_obstacles, retained)
        self.create_subscription(Odometry, '/state_estimation', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, '/localization_ready', self.on_ready, 10)
        self.create_subscription(PointStamped, '/go2_ground_nav/clicked_goal', self.on_goal, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_reset, 10)
        self.create_subscription(Empty, '/go2_ground_nav/reset_navigation', self.on_reset, 10)
        self.create_timer(1.0 / self.rate, self.tick)

    def on_ready(self, message):
        self.ready = message.data

    def on_reset(self, message):
        self.integration_goal_stamp_ns = 0
        header = getattr(message, 'header', None)
        stamp = (header.stamp.sec * 1000000000 + header.stamp.nanosec) if header else 0
        self.reset_stamp_ns = stamp if stamp > 0 else self.get_clock().now().nanoseconds
        self.core.reset()
        self.publish(self.core.stop('WAIT_NEW_PATH'))

    def on_goal(self, message):
        stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        if stamp <= 0:
            stamp = self.get_clock().now().nanoseconds
        if stamp < self.integration_goal_stamp_ns:
            return
        self.integration_goal_stamp_ns = stamp
        self.last_status_time = 0.0
        # DDS has no ordering across the goal and path topics. If a path was
        # generated after this click and arrived first, it already supersedes
        # the old task and must not be discarded by a delayed goal callback.
        if self.core.route_id is not None and self.core.route_id >= stamp:
            return
        self.reset_stamp_ns = max(self.reset_stamp_ns, stamp)
        self.core.reset()
        self.publish(self.core.stop('WAIT_NEW_PATH'))

    def on_path(self, message):
        stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        if not message.poses:
            self.core.reset()
            self.publish(self.core.stop('WAIT_NEW_PATH'))
            return
        if stamp < self.reset_stamp_ns:
            return
        if message.header.frame_id.lstrip('/') != 'map':
            self.core.reset()
            self.publish(self.core.stop('INVALID_PATH_FRAME'))
            return
        points = []
        for p in message.poses:
            if p.header.frame_id and p.header.frame_id.lstrip('/') != 'map':
                self.core.reset()
                self.publish(self.core.stop('INVALID_PATH_FRAME'))
                return
            q = p.pose.orientation
            norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
            if not math.isfinite(norm) or norm < 0.9 or norm > 1.1:
                self.core.reset()
                self.publish(self.core.stop('INVALID_PATH_ORIENTATION'))
                return
            points.append((p.pose.position.x, p.pose.position.y, yaw(q)))
        if not self.core.set_path(points, stamp):
            self.publish(self.core.stop('INVALID_PATH'))

    def on_grid(self, message):
        if message.header.frame_id.lstrip('/') != 'map':
            self.costmap = None
            return
        stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        self.pending_grids[stamp] = message
        self.install_collision_map(stamp)

    def on_obstacles(self, message):
        if message.header.frame_id.lstrip('/') != 'map':
            self.costmap = None
            return
        stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        self.pending_obstacles[stamp] = message
        self.install_collision_map(stamp)

    def install_collision_map(self, stamp):
        # DDS can deliver the two latched topics in either order. Install one
        # complete snapshot atomically; keep the previous complete map while
        # its successor's companion arrives, rather than toggling stop/start.
        for pending in (self.pending_grids, self.pending_obstacles):
            for key in sorted(pending)[:-4]:
                del pending[key]
        if stamp <= self.map_stamp_ns or stamp not in self.pending_grids or stamp not in self.pending_obstacles:
            return
        message = self.pending_grids[stamp]
        obstacles = self.pending_obstacles[stamp]
        try:
            radius = float(obstacles.cell_width) * 0.5
            if not math.isfinite(radius) or radius < 0 or abs(obstacles.cell_height - obstacles.cell_width) > 1e-6:
                raise ValueError('invalid obstacle circle radius')
            p = message.info.origin
            candidate = GridMap(message.info.width, message.info.height,
                message.info.resolution, p.position.x, p.position.y, message.data,
                yaw(p.orientation), self.allow_unknown,
                obstacle_points=[(point.x, point.y) for point in obstacles.cells],
                planning_radius=radius, precise_geometry=True)
            self.costmap, self.map_stamp_ns = candidate, stamp
            for pending in (self.pending_grids, self.pending_obstacles):
                for key in list(pending):
                    if key <= stamp:
                        del pending[key]
        except (ValueError, TypeError):
            self.costmap = None

    def on_odom(self, message):
        if message.header.frame_id.lstrip('/') != 'map':
            return
        p, q = message.pose.pose.position, message.pose.pose.orientation
        values = (p.x, p.y, q.x, q.y, q.z, q.w)
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if not all(math.isfinite(v) for v in values) or norm < 0.9 or norm > 1.1:
            return
        heading = yaw(q)
        c, s = math.cos(heading), math.sin(heading)
        self.pose = (p.x - c*self.offset_x + s*self.offset_y,
                     p.y - s*self.offset_x - c*self.offset_y, heading)
        self.odom_received = time.monotonic()
        self.odom_stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def publish(self, result):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'vehicle'
        message.twist.linear.x, message.twist.angular.z = result.speed, result.yaw_rate
        self.command_pub.publish(message)
        maneuver = []
        core = self.core
        if (core.route_id is not None and not core.finished and not core.replan_pending and
                core._phase_index < len(core._phases)):
            phase = core._phases[core._phase_index]
            if phase['direction'] <= 0:
                start = sum(len(p['points']) - 1 for p in core._phases[:core._phase_index])
                maneuver = [core.route_id, start, start + len(phase['points']) - 1]
        self.maneuver_pub.publish(UInt64MultiArray(data=maneuver))
        now = time.monotonic()
        if result.replan and now - self.last_replan >= 0.5:
            self.replan_pub.publish(Empty())
            self.last_replan = now
        if (result.status != self.last_status or result.phase != self.last_phase or
                now - self.last_status_time >= 1.0):
            payload = {'state': result.status, 'speed': result.speed, 'yaw_rate': result.yaw_rate,
                'goal_stamp_ns': self.integration_goal_stamp_ns, 'route_id': self.core.route_id,
                'actual_yaw_rate': result.actual_yaw_rate, 'progress': result.progress,
                'remaining': result.remaining, 'replan': result.replan,
                'selected_lookahead': result.selected_lookahead,
                'phase': result.phase, 'direction': result.direction}
            encoded = json.dumps(payload, separators=(',', ':'))
            self.status_pub.publish(String(data=encoded))
            self.get_logger().info(encoded)
            self.last_status, self.last_status_time = result.status, now
            self.last_phase = result.phase

    def tick(self):
        now = time.monotonic()
        dt, self.last_tick = now - self.last_tick, now
        source_age = self.get_clock().now().nanoseconds * 1e-9 - self.odom_stamp
        if not self.ready:
            result = self.core.stop('WAIT_LOCALIZATION')
        elif self.pose is None or now - self.odom_received > self.odom_timeout or not -0.05 <= source_age <= self.odom_timeout:
            result = self.core.stop('WAIT_ODOMETRY')
        elif self.costmap is None:
            result = self.core.stop('WAIT_COSTMAP')
        else:
            result = self.core.step(self.pose, dt, self.costmap)
        self.publish(result)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HybridFollowerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish(node.core.stop('SHUTDOWN'))
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
