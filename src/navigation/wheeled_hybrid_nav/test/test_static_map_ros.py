#!/usr/bin/env python3
"""Fixed-map planner checks in a private ROS domain, without motion publishers."""
import hashlib
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

# Reuse message builders, not the dynamic-mode test case (or its tests).
from test_visibility_ros import cloud, stamp

# The helper module has its own test domain; select ours before rclpy.init and
# before spawning the planner so neither process can join a hardware session.
os.environ['ROS_DOMAIN_ID'] = '193'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped
from nav_msgs.msg import GridCells, OccupancyGrid, Odometry, Path as NavPath
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String


class StaticMapROS(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ['ROS_DOMAIN_ID'] = '193'
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        default = (Path(__file__).resolve().parents[4] / 'install_hybrid' /
                   'wheeled_hybrid_nav/lib/wheeled_hybrid_nav/hybrid_planner')
        cls.executable = os.environ.get('HYBRID_PLANNER_EXEC', str(default))
        cls.algorithm = os.environ.get('TEST_PLANNING_ALGORITHM', 'hybrid')
        if not os.path.isfile(cls.executable):
            raise RuntimeError('Set HYBRID_PLANNER_EXEC to the built hybrid_planner')
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('synthetic_static_map_test')
        self.addCleanup(self.node.destroy_node)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name, topic, message_type, qos in (
            ('terrain', '/far_pcd_terrain_adapter/terrain_cloud', PointCloud2, latched),
            ('shared', '/go2_ground_nav/shared_obstacles', PointCloud2, 10),
            ('raw', '/utlidar/transformed_cloud', PointCloud2, 10),
            ('odom', '/state_estimation', Odometry, 10),
            ('ready', '/localization_ready', Bool, 10),
            ('initial', '/initialpose', PoseWithCovarianceStamped, 10),
            ('goal', '/go2_ground_nav/clicked_goal', PointStamped, 10),
        ):
            setattr(self, name, self.node.create_publisher(message_type, topic, qos))
        self.grids, self.circles, self.snapshots = {}, {}, []
        self.snapshot_stamps = set()
        self.path, self.status = None, ''
        self.node.create_subscription(OccupancyGrid, '/hybrid_astar/costmap',
                                      lambda m: self.remember(self.grids, m), latched)
        self.node.create_subscription(GridCells, '/hybrid_astar/collision_obstacles',
                                      lambda m: self.remember(self.circles, m), latched)
        self.node.create_subscription(NavPath, '/hybrid_astar/path', self.on_path, latched)
        self.node.create_subscription(String, '/hybrid_astar/status', self.on_status, 10)
        self.localized = True
        self.node.create_timer(.1, self.publish_inputs)
        self.log = tempfile.TemporaryFile(mode='w+')
        self.addCleanup(self.log.close)
        args = [self.executable, '--ros-args']
        parameters = {
            'planning_algorithm': self.algorithm,
            'static_map_only': 'true', 'resolution': '0.05', 'planning_radius': '0.30',
            'sensor_offset_x': '0.0', 'sensor_offset_y': '0.0',
            'max_iterations': '10000', 'max_on_approach_iterations': '100',
            'visibility.enabled': 'true',
            'visibility.lidar_rotation': '[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]',
            'visibility.lidar_translation': '[0.0, 0.0, 0.0]',
            'visibility.adapter_translation': '[0.0, 0.0, 0.0]',
        }
        for name, value in parameters.items():
            args += ['-p', name + ':=' + value]
        self.process = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT,
                                        start_new_session=True)
        self.addCleanup(self.stop_process)
        # Shared/raw may deliberately have no subscribers in static mode.
        self.wait_for(lambda: all(p.get_subscription_count() > 0 for p in
                                 (self.terrain, self.odom, self.goal, self.initial)))
        self.floor = [(i/10., j/10., 0., 0.)
                      for i in range(-10, 51) for j in range(-20, 21)]
        self.pole = (2., .8, .5, .5)
        self.load_terrain(self.floor + [self.pole])
        self.wait_for(lambda: 'mode=STATIC_MAP_ONLY' in self.status)
        self.assertIn('algorithm=' + self.algorithm, self.status)

    def stop_process(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=3)

    def pump(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=max(0., min(.02, end-time.monotonic())))

    def wait_for(self, predicate, timeout=8.):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end and self.process.poll() is None:
            self.pump(.02)
        if not predicate():
            self.log.seek(0)
            self.fail('Planner expectation timed out; status={}\n{}'.format(self.status, self.log.read()))

    def publish_inputs(self):
        message = Odometry()
        message.header.frame_id, message.child_frame_id = 'map', 'body'
        stamp(message, time.time())
        message.pose.pose.orientation.w = 1.
        self.odom.publish(message)
        self.ready.publish(Bool(data=self.localized))

    def on_path(self, message):
        self.path = message

    def on_status(self, message):
        self.status = message.data

    def remember(self, destination, message):
        key = (message.header.stamp.sec, message.header.stamp.nanosec)
        destination[key] = message
        if key in self.grids and key in self.circles and key not in self.snapshot_stamps:
            self.snapshot_stamps.add(key)
            self.snapshots.append((self.grids[key], self.circles[key]))

    def load_terrain(self, points):
        previous = len(self.snapshots)
        self.terrain.publish(cloud(points, time.time()))
        self.wait_for(lambda: len(self.snapshots) > previous)

    @staticmethod
    def snapshot_hash(pair):
        grid, circles = pair
        geometry = (grid.header.frame_id, grid.info.width, grid.info.height,
                    grid.info.resolution, grid.info.origin.position.x,
                    grid.info.origin.position.y, tuple(grid.data),
                    circles.header.frame_id, circles.cell_width, circles.cell_height,
                    tuple(sorted((p.x, p.y, p.z) for p in circles.cells)))
        return hashlib.sha256(repr(geometry).encode()).hexdigest()

    def path_hash(self):
        geometry = [(p.pose.position.x, p.pose.position.y,
                     p.pose.orientation.z, p.pose.orientation.w) for p in self.path.poses]
        return hashlib.sha256(repr(geometry).encode()).hexdigest()

    def cell(self, x, y):
        grid = self.snapshots[-1][0]
        ix = math.floor((x-grid.info.origin.position.x)/grid.info.resolution)
        iy = math.floor((y-grid.info.origin.position.y)/grid.info.resolution)
        self.assertTrue(0 <= ix < grid.info.width and 0 <= iy < grid.info.height)
        return grid.data[iy*grid.info.width+ix]

    def select_goal(self, x=4., y=0.):
        previous = self.path.header.stamp if self.path else None
        message = PointStamped()
        message.header.frame_id = 'map'
        stamp(message, time.time())
        message.point.x, message.point.y = x, y
        self.goal.publish(message)
        self.wait_for(lambda: self.path is not None and self.path.header.stamp != previous)
        return message

    def test_integration_goal_and_collision_stamps_survive_static_mode(self):
        message = self.select_goal()
        goal_stamp = message.header.stamp.sec*1000000000+message.header.stamp.nanosec
        grid_stamp = self.snapshots[-1][0].header.stamp
        map_stamp = grid_stamp.sec*1000000000+grid_stamp.nanosec
        self.wait_for(lambda: self.path is not None and len(self.path.poses) >= 2
                      and 'integration_goal_stamp_ns='+str(goal_stamp) in self.status)
        self.assertIn('integration_map_stamp_ns='+str(map_stamp), self.status)
        self.assertIn('integration_map_dirty=0', self.status)
        route = self.path_hash()
        # A delayed older target must not replace the route owned by this task.
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(goal_stamp-1, 1000000000)
        message.point.x = message.point.y = 0.
        self.goal.publish(message)
        self.pump(.5)
        self.assertIn('integration_goal_stamp_ns='+str(goal_stamp), self.status)
        self.assertEqual(self.path_hash(), route)

    def assert_unchanged(self, baseline, history_start):
        reference = self.snapshots[history_start-1]
        header = reference[0].header.stamp
        baseline_stamp = (header.sec, header.nanosec)
        self.assertEqual(self.snapshot_hash(self.snapshots[-1]), baseline)
        self.assertTrue(all(self.snapshot_hash(pair) == baseline
                            for pair in self.snapshots[history_start:]),
                        'A transient map/collision change must not be hidden by a later restore')
        # Also catch a changed publication whose matching companion never arrived.
        self.assertTrue(all(self.snapshot_hash((grid, reference[1])) == baseline
                            for key, grid in self.grids.items() if key >= baseline_stamp))
        self.assertTrue(all(self.snapshot_hash((reference[0], circles)) == baseline
                            for key, circles in self.circles.items() if key >= baseline_stamp))
        self.assertIn('mode=STATIC_MAP_ONLY', self.status)

    def publish_live_inputs(self, shared):
        for _ in range(4):
            value = time.time()
            self.publish_inputs()
            self.shared.publish(cloud(shared, value))
            # Origin (0,0,0) -> (4,1.6,1) passes through the fixed pole.
            # In dynamic mode confirmed free rays would remove that map point.
            self.raw.publish(cloud([(4., 1.6, 1., 0.)], value, raw=True))
            self.pump(.15)
        self.pump(.4)

    def test_route_without_shared_and_live_inputs_cannot_change_fixed_snapshot(self):
        # No shared message has been sent: its availability is not a prerequisite.
        self.select_goal()
        self.wait_for(lambda: self.path is not None and len(self.path.poses) >= 2)
        baseline = self.snapshot_hash(self.snapshots[-1])
        path_hash, path_stamp = self.path_hash(), self.path.header.stamp
        history_start = len(self.snapshots)
        # A current-centre hit and a hit on the straight route would block dynamic mode.
        self.publish_live_inputs([(0., 0., .5, 1.), (2., 0., .5, 1.)])
        self.publish_live_inputs([])
        self.assert_unchanged(baseline, history_start)
        self.assertEqual(self.path_hash(), path_hash)
        self.assertEqual(self.path.header.stamp, path_stamp)
        self.assertEqual(len(self.snapshots[-1][1].cells), 1)
        self.assertEqual(self.cell(2., .8), 100)
        end = self.path.poses[-1].pose.position
        self.assertLessEqual(math.hypot(end.x-4., end.y), .2)

    def test_fixed_wall_stays_impassable_after_empty_shared_and_free_rays(self):
        wall = [(2., j/20., .5, .5) for j in range(-48, 49)]
        self.load_terrain(self.floor + wall)
        self.assertEqual(self.cell(2., 0.), 100)
        baseline, begin = self.snapshot_hash(self.snapshots[-1]), len(self.snapshots)
        self.select_goal()
        self.wait_for(lambda: self.status.startswith('NO_PATH'), timeout=15.)
        self.assertFalse(self.path.poses)
        self.publish_live_inputs([])
        self.assert_unchanged(baseline, begin)
        self.assertFalse(self.path.poses)
        self.assertTrue(self.status.startswith('NO_PATH'), self.status)

    def test_unknown_gap_is_not_ground_support(self):
        floor = [p for p in self.floor if p[0] < 1.6 or p[0] > 2.4]
        self.load_terrain(floor)
        self.assertEqual(self.cell(2., 0.), -1)
        baseline, begin = self.snapshot_hash(self.snapshots[-1]), len(self.snapshots)
        self.select_goal()
        self.wait_for(lambda: self.status.startswith('NO_PATH'), timeout=15.)
        self.assertFalse(self.path.poses)
        self.publish_live_inputs([(2., 0., .5, 1.)])
        self.assert_unchanged(baseline, begin)
        self.assertEqual(self.cell(2., 0.), -1)
        self.assertFalse(self.path.poses)

    def test_relocalization_and_readiness_changes_retain_fixed_terrain(self):
        self.select_goal()
        self.wait_for(lambda: self.path is not None and bool(self.path.poses))
        baseline, begin = self.snapshot_hash(self.snapshots[-1]), len(self.snapshots)
        self.localized = False
        self.pump(.5)
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        stamp(initial, time.time())
        initial.pose.pose.orientation.w = 1.
        self.initial.publish(initial)
        self.wait_for(lambda: self.path is not None and not self.path.poses)
        self.assert_unchanged(baseline, begin)
        self.localized = True
        self.pump(.3)
        # No terrain republish: a new goal must reuse the retained fixed snapshot.
        self.select_goal()
        self.wait_for(lambda: self.path is not None and bool(self.path.poses))
        self.assert_unchanged(baseline, begin)
        self.assertEqual(self.cell(2., .8), 100)


if __name__ == '__main__':
    unittest.main(verbosity=2)
