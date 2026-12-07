#!/usr/bin/env python3
"""Synthetic, isolated ROS checks of the real planner's visibility inputs.

Goals are synthetic and isolated; there is no velocity, follower, or hardware publisher.
"""
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time
import unittest

os.environ['ROS_DOMAIN_ID'] = '192'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped
from nav_msgs.msg import GridCells, OccupancyGrid, Odometry, Path as NavPath
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String


def stamp(message, value):
    ns = int(value * 1_000_000_000)
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(ns, 1_000_000_000)


def cloud(points, value, raw=False):
    message = PointCloud2()
    message.header.frame_id = 'body' if raw else 'map'
    stamp(message, value)
    message.height, message.width = 1, len(points)
    message.fields = [PointField(name=name, offset=4 * i,
                                 datatype=PointField.FLOAT32, count=1)
                      for i, name in enumerate(('x', 'y', 'z', 'time' if raw else 'intensity'))]
    message.point_step = 16
    message.row_step = 16 * len(points)
    message.is_dense = True
    message.data = b''.join(struct.pack('<ffff', *point) for point in points)
    return message


class VisibilityROS(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        default = (Path(__file__).resolve().parents[4] / 'install_hybrid' /
                   'wheeled_hybrid_nav/lib/wheeled_hybrid_nav/hybrid_planner')
        cls.executable = os.environ.get('HYBRID_PLANNER_EXEC', str(default))
        if not os.path.isfile(cls.executable):
            raise RuntimeError('Set HYBRID_PLANNER_EXEC to the built hybrid_planner executable')
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('synthetic_visibility_test')
        self.addCleanup(self.node.destroy_node)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.terrain = self.node.create_publisher(
            PointCloud2, '/far_pcd_terrain_adapter/terrain_cloud', latched)
        self.raw = self.node.create_publisher(PointCloud2, '/utlidar/transformed_cloud', 10)
        self.odom = self.node.create_publisher(Odometry, '/state_estimation', 10)
        self.ready = self.node.create_publisher(Bool, '/localization_ready', 10)
        self.shared = self.node.create_publisher(PointCloud2, '/go2_ground_nav/shared_obstacles', 10)
        self.initial = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.grids, self.circles, self.status = {}, {}, ''
        self.node.create_subscription(OccupancyGrid, '/hybrid_astar/costmap',
                                      lambda m: self.remember(self.grids, m), latched)
        self.node.create_subscription(GridCells, '/hybrid_astar/collision_obstacles',
                                      lambda m: self.remember(self.circles, m), latched)
        self.node.create_subscription(String, '/hybrid_astar/status', self.on_status, 10)
        self.log = tempfile.TemporaryFile(mode='w+')
        self.addCleanup(self.log.close)
        args = [self.executable, '--ros-args']
        parameters = {
            'resolution': '0.05', 'planning_radius': '0.30',
            'sensor_offset_x': '0.0', 'sensor_offset_y': '0.0',
            'visibility.enabled': 'true',
            'visibility.lidar_rotation': '[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]',
            'visibility.lidar_translation': '[0.0, 0.0, 0.0]',
            'visibility.adapter_translation': '[0.0, 0.0, 0.0]',
        }
        if self._testMethodName == 'test_nonzero_lidar_and_adapter_extrinsics':
            parameters.update({
                'visibility.lidar_rotation': '[0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]',
                'visibility.lidar_translation': '[1.0, 0.0, 0.0]',
                'visibility.adapter_translation': '[0.2, 0.0, 0.0]',
            })
        for name, value in parameters.items():
            args += ['-p', name + ':=' + value]
        self.process = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT,
                                        start_new_session=True)
        self.addCleanup(self.stop_process)
        self.wait_for(lambda: all(p.get_subscription_count() for p in
                                 (self.terrain, self.raw, self.odom, self.ready, self.shared, self.initial)))
        # Synthetic floor support exists on both sides of the one stale map point.
        floor = [(i / 10., j / 10., 0., 0.) for i in range(41) for j in range(-10, 11)]
        self.terrain.publish(cloud(floor + [(2., 0., .5, .5)], time.time()))
        self.assert_obstacle(True)

    def stop_process(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=3)

    def remember(self, destination, message):
        key = (message.header.stamp.sec, message.header.stamp.nanosec)
        destination[key] = message
        if len(destination) > 20:
            del destination[min(destination)]

    def on_status(self, message):
        self.status = message.data

    def pump(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=min(.02, end - time.monotonic()))

    def wait_for(self, predicate, timeout=5.):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end and self.process.poll() is None:
            self.pump(.02)
        if not predicate():
            self.log.seek(0)
            self.fail('Planner expectation timed out; status={}\n{}'.format(self.status, self.log.read()))

    def pair(self):
        common = self.grids.keys() & self.circles.keys()
        return (self.grids[max(common)], self.circles[max(common)]) if common else None

    def occupied(self):
        pair = self.pair()
        if pair is None:
            return None
        grid, circles = pair
        present = any(math.hypot(p.x - 2., p.y) < .001 for p in circles.cells)
        x = int(math.floor((2. - grid.info.origin.position.x) / grid.info.resolution))
        y = int(math.floor(-grid.info.origin.position.y / grid.info.resolution))
        value = grid.data[y * grid.info.width + x]
        # A matching stamp must describe identical collision geometry for both consumers.
        self.assertEqual(value == 100, present, 'Grid/circle snapshot disagrees')
        if not present:
            self.assertGreaterEqual(value, 0, 'Clearing obstacles must retain observed floor support')
        return present

    def assert_obstacle(self, expected):
        self.wait_for(lambda: self.occupied() is expected)

    def pose(self, value, y=0., yaw=0.):
        message = Odometry()
        message.header.frame_id = 'map'
        message.child_frame_id = 'body'
        stamp(message, value)
        message.pose.pose.position.y = y
        message.pose.pose.orientation.z = math.sin(yaw * .5)
        message.pose.pose.orientation.w = math.cos(yaw * .5)
        self.odom.publish(message)

    def scan(self, points=((3., 0., .75, 0.),), age=0., with_pose=True,
             localized=True, delay=.14):
        if localized is not None:
            self.ready.publish(Bool(data=localized))
            self.pump(.025)
        value = time.time() - age
        if with_pose:
            self.pose(value if 0. <= age <= .5 else time.time())
        self.pump(.025)
        self.raw.publish(cloud(points, value, raw=True))
        self.pump(delay)
        return value

    def scans(self, **kwargs):
        for _ in range(3):
            self.scan(**kwargs)

    def test_confirmed_free_rays_clear_and_current_hits_restore(self):
        self.scan()
        self.scan()
        self.assert_obstacle(True)
        self.scan()
        self.assert_obstacle(False)
        self.wait_for(lambda: 'cleared_static=1' in self.status)
        self.shared.publish(cloud([(2., 0., .5, 1.)], time.time()))
        self.assert_obstacle(True)
        self.shared.publish(cloud([], time.time()))
        self.assert_obstacle(False)
        self.scan(points=((2., 0., .5, 0.),))
        self.assert_obstacle(True)
        self.wait_for(lambda: 'cleared_static=0' in self.status)

    def test_negative_terrain_survives_free_rays_and_exports_missing_support(self):
        floor=[(i/10.,j/10.,0.,0.) for i in range(41) for j in range(-10,11)]
        self.terrain.publish(cloud(floor+[(2.,0.,-.3,-2.)],time.time()))
        self.wait_for(lambda: self.pair() is not None and any(p.z<0 for p in self.pair()[1].cells))
        self.scans(points=((3.,0.,-.45,0.),))
        self.scans(points=((3.,0.,.75,0.),))
        grid,circles=self.pair()
        self.assertTrue(any(abs(p.x-2)<.01 for p in circles.cells))
        x=int((2-grid.info.origin.position.x)/grid.info.resolution)
        y=int((.35-grid.info.origin.position.y)/grid.info.resolution)
        self.assertEqual(grid.data[y*grid.info.width+x],-1)
        self.assertIn('cleared_static=0',self.status)

    def test_no_returns_occlusion_and_under_table_are_not_free_evidence(self):
        self.ready.publish(Bool(data=True))
        self.pose(time.time())
        self.pump(.3)
        self.assert_obstacle(True)
        for points in ((), ((1., 0., .25, 0.),), ((3., 0., .15, 0.),)):
            self.scans(points=points)
            self.assert_obstacle(True)
        self.scans()
        self.assert_obstacle(False)

    def test_inflation_cannot_publish_unknown_ground_as_supported(self):
        floor = [(i / 10., j / 10., 0., 0.) for i in range(41) for j in range(-10, 11)]
        self.terrain.publish(cloud(floor + [(2., 1.4, .5, .5)], time.time()))
        self.wait_for(lambda: self.pair() is not None and any(
            abs(p.y - 1.4) < .001 for p in self.pair()[1].cells))
        grid, _ = self.pair()
        x = int(math.floor((2. - grid.info.origin.position.x) / grid.info.resolution))
        y = int(math.floor((1.25 - grid.info.origin.position.y) / grid.info.resolution))
        # The obstacle inflates over this cell, but the floor never supported it.
        self.assertEqual(grid.data[y * grid.info.width + x], -1)

    def test_invalid_time_pose_and_localization_cannot_clear(self):
        self.scans(with_pose=False)
        self.assert_obstacle(True)
        self.scans(localized=False)
        self.assert_obstacle(True)
        self.scans(age=1.)
        self.assert_obstacle(True)
        self.scans(age=-1.)
        self.assert_obstacle(True)
        # Maintain odometry while readiness expires, isolating the readiness check.
        for _ in range(6):
            self.pose(time.time())
            self.pump(.15)
        self.scans(localized=None)
        self.assert_obstacle(True)
        self.scans()
        self.assert_obstacle(False)

    def test_source_gap_drops_pending_rays_but_retains_session_map(self):
        self.scans()
        self.assert_obstacle(False)
        value = time.time()
        self.ready.publish(Bool(data=True))
        self.pose(value)
        self.pump(.025)
        # A hit needing a future pose must not survive an intervening source gap.
        self.raw.publish(cloud([(2., 0., .5, 150.)], value, raw=True))
        self.wait_for(lambda: 'ray_pending=1' in self.status)
        for _ in range(7):
            self.ready.publish(Bool(data=True))
            self.pump(.1)
        self.pose(time.time())
        self.pump(.3)
        self.assert_obstacle(False)
        self.assertIn('cleared_static=1', self.status)
        self.assertIn('ray_pending=0', self.status)
        self.scan(points=((2., 0., .5, 0.),))
        self.assert_obstacle(True)

    def test_source_gap_accepts_first_hit_at_new_pose_timestamp(self):
        self.scans()
        self.assert_obstacle(False)
        for _ in range(7):
            self.ready.publish(Bool(data=True))
            self.pump(.1)
        value = time.time()
        self.pose(value)
        self.pump(.025)
        self.raw.publish(cloud([(2., 0., .5, 0.)], value - .001, raw=True))
        self.pump(.15)
        self.assert_obstacle(False)
        # The first scan exactly matched to the new pose is valid after the gap.
        self.raw.publish(cloud([(2., 0., .5, 0.)], value, raw=True))
        self.assert_obstacle(True)

    def test_ready_heartbeat_timeout_pauses_without_losing_session_map(self):
        self.scans()
        self.assert_obstacle(False)
        # Continuous odometry isolates heartbeat expiry from a source-time gap.
        for _ in range(7):
            self.pose(time.time())
            self.pump(.15)
        self.wait_for(lambda: 'visibility=WAIT_LOCALIZATION' in self.status)
        self.assert_obstacle(False)
        self.scan(points=((2., 0., .5, 0.),), localized=None)
        self.pump(.2)
        self.assert_obstacle(False)
        self.assertIn('cleared_static=1', self.status)
        # A renewed true heartbeat resumes processing without a synthetic false transition.
        self.scan(points=((2., 0., .5, 0.),))
        self.assert_obstacle(True)

    def test_delayed_executor_retains_clearing_after_queued_odometry(self):
        self.scans()
        self.assert_obstacle(False)
        # This isolated planner has no follower or hardware publishers. Pausing it
        # reproduces a long planning callback while real ROS input queues fill.
        os.kill(self.process.pid, signal.SIGSTOP)
        try:
            for _ in range(26):
                self.ready.publish(Bool(data=True))
                self.pose(time.time())
                self.pump(.05)
        finally:
            os.kill(self.process.pid, signal.SIGCONT)
        self.scan(points=(), delay=.3)
        self.pump(.3)
        self.assert_obstacle(False)
        self.assertIn('cleared_static=1', self.status)

    def test_explicit_localization_loss_restores_session_map(self):
        self.scans()
        self.assert_obstacle(False)
        self.ready.publish(Bool(data=False))
        self.assert_obstacle(True)
        self.scans(localized=None)
        self.assert_obstacle(True)
        self.scans()
        self.assert_obstacle(False)

    def test_position_jump_restores_session_map(self):
        self.scans()
        self.assert_obstacle(False)
        self.pose(time.time(), y=3.)
        self.assert_obstacle(True)

    def test_yaw_jump_restores_session_map(self):
        self.scans()
        self.assert_obstacle(False)
        self.pose(time.time(), yaw=math.pi)
        self.assert_obstacle(True)

    def test_yaw_jump_after_source_gap_restores_session_map(self):
        self.scans()
        self.assert_obstacle(False)
        for _ in range(7):
            self.ready.publish(Bool(data=True))
            self.pump(.1)
        self.pose(time.time(), yaw=math.pi)
        self.assert_obstacle(True)

    def test_position_jump_after_source_gap_restores_session_map(self):
        self.scans()
        self.assert_obstacle(False)
        for _ in range(10):
            self.ready.publish(Bool(data=True))
            self.pump(.1)
        self.pose(time.time(), y=3.)
        self.assert_obstacle(True)

    def test_raw_source_pose_is_used_instead_of_latest_odometry(self):
        for _ in range(3):
            value = time.time()
            self.ready.publish(Bool(data=True))
            self.pose(value - .2, y=0.)
            self.pose(value - .1, y=.4)
            self.pose(value, y=.8)
            self.pump(.025)
            # At +150 ms the interpolated origin is y=.6; only that ray hits (2,0,.5).
            self.raw.publish(cloud([(3., -.9, .75, 150.)], value - .2, raw=True))
            self.pump(.32)
        self.assert_obstacle(False)

    def test_nonzero_lidar_and_adapter_extrinsics(self):
        # Physical origin (1,.2,0) to endpoint (3,-.2,1) crosses the stale map point.
        self.scans(points=((-.2, -2., 1., 0.),))
        self.assert_obstacle(False)

    def test_blocked_goal_recovers_without_reselecting_after_observed_clearing(self):
        goal_pub = self.node.create_publisher(PointStamped, '/go2_ground_nav/clicked_goal', 10)
        paths = []
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(NavPath, '/hybrid_astar/path', paths.append, latched)
        self.wait_for(lambda: goal_pub.get_subscription_count() > 0)
        self.ready.publish(Bool(data=True))
        self.pose(time.time())
        self.pump(.05)
        goal = PointStamped()
        goal.header.frame_id = 'map'
        stamp(goal, time.time())
        goal.point.x = 2.
        goal_pub.publish(goal)
        self.wait_for(lambda: self.status.startswith('GOAL_OCCUPIED_OR_OUTSIDE_SUPPORT'))
        self.assertTrue(paths)
        self.assertFalse(paths[-1].poses)
        self.scans()
        self.assert_obstacle(False)
        self.wait_for(lambda: bool(paths) and len(paths[-1].poses) >= 2)
        end = paths[-1].poses[-1].pose.position
        self.assertLessEqual(math.hypot(end.x - 2., end.y), .2)

    def test_clearing_air_does_not_invent_ground_support(self):
        floor = [(i / 10., j / 10., 0., 0.) for i in range(41)
                 for j in list(range(-30, -19)) + list(range(20, 31))]
        previous = max(self.grids)
        self.terrain.publish(cloud(floor + [(2., 0., .5, .5)], time.time()))
        self.wait_for(lambda: any(key > previous and key in self.circles for key in self.grids))
        self.scans()
        self.wait_for(lambda: self.pair() is not None and not any(
            math.hypot(p.x - 2., p.y) < .001 for p in self.pair()[1].cells))
        grid = self.pair()[0]
        x = int(math.floor((2. - grid.info.origin.position.x) / grid.info.resolution))
        y = int(math.floor(-grid.info.origin.position.y / grid.info.resolution))
        self.assertEqual(grid.data[y * grid.info.width + x], -1)

    def test_initialpose_restores_static_and_fences_delayed_old_scans(self):
        self.scans()
        self.assert_obstacle(False)
        reset_time = time.time()
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        stamp(initial, reset_time)
        initial.pose.pose.orientation.w = 1.
        self.initial.publish(initial)
        self.assert_obstacle(True)
        self.ready.publish(Bool(data=True))
        for offset in (.22, .11, .001):
            value = reset_time - offset
            self.pose(value)
            self.pump(.005)
            self.raw.publish(cloud([(3., 0., .75, 0.)], value, raw=True))
            self.pump(.005)
        self.pump(.22)
        self.assert_obstacle(True)
        self.scans()
        self.assert_obstacle(False)
        stamp(initial, time.time())
        self.initial.publish(initial)
        self.assert_obstacle(True)
        self.scans(localized=None)
        self.assert_obstacle(True)
        self.scans()
        self.assert_obstacle(False)


if __name__ == '__main__':
    unittest.main(verbosity=2)
