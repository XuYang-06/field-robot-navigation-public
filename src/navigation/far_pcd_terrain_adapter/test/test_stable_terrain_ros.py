#!/usr/bin/env python3
"""Exercise the real adapter with a synthetic PCD, no hardware/control publishers."""
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time
import unittest

os.environ['ROS_DOMAIN_ID'] = '193'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Empty, String


class StableTerrainROS(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.executable = os.environ['TERRAIN_ADAPTER_EXEC']
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        points = [(i / 10. + .05, j / 10. + .05, -.601 if i < 30 else -.599, 0.)
                  for i in range(60) for j in range(-5, 5)]
        points += [(i / 10. + .05, j / 10. + .05, .399, 0.)
                   for i in range(90, 110) for j in range(-5, 5)]
        # An adjacent 5 cm step must remain unreachable with the physical 4 cm limit.
        points += [(i / 10. + .05, j / 10. + .05, -.549, 0.)
                   for i in range(60, 80) for j in range(-5, 5)]
        self.map_path = Path(self.directory.name) / 'floor.pcd'
        self.map_path.write_text(
            '# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\n'
            'SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
            f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
            f'POINTS {len(points)}\nDATA ascii\n' +
            ''.join(' '.join(map(str, p)) + '\n' for p in points))
        self.node = rclpy.create_node('stable_terrain_test')
        self.addCleanup(self.node.destroy_node)
        self.odom = self.node.create_publisher(Odometry, '/state_estimation', 10)
        self.ready = self.node.create_publisher(Bool, '/localization_ready', 10)
        self.initial = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.reset = self.node.create_publisher(Empty, '/go2_ground_nav/reset_navigation', 10)
        self.message, self.status = None, ''
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(PointCloud2, '/far_pcd_terrain_adapter/terrain_cloud',
                                      self.on_cloud, latched)
        self.node.create_subscription(String, '/far_pcd_terrain_adapter/status',
                                      self.on_status, latched)
        self.log = tempfile.TemporaryFile(mode='w+')
        self.addCleanup(self.log.close)
        self.process = None
        self.addCleanup(self.stop_process)

    def on_cloud(self, message):
        self.message = message

    def on_status(self, message):
        self.status = message.data

    def start(self, stable=True):
        parameters = {
            'map.pcd_path': str(self.map_path), 'map.source_voxel_size': '0.0',
            'map.publish_full_map': 'false', 'global_route.enabled': 'false',
            'dynamic_obstacles.enabled': 'false', 'runtime.publish_rate_hz': '10.0',
            'surface.max_height_delta': '0.04', 'surface.z_resolution': '0.05',
            'surface.stair_enabled': 'false', 'layer_tracking.local_radius': '1.0',
            'layer_tracking.ground_fill_radius': '0.0',
            'layer_tracking.robot_ground_offset': '0.85',
            'layer_tracking.search_below_min': '0.77',
            'layer_tracking.search_below_max': '0.93',
        }
        if stable:
            parameters['layer_tracking.stable_global_terrain'] = 'true'
        args = [self.executable, '--ros-args']
        for name, value in parameters.items():
            args += ['-p', name + ':=' + value]
        self.process = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT,
                                        start_new_session=True)
        self.wait_for(lambda: self.odom.get_subscription_count() > 0 and
                      (not stable or (self.ready.get_subscription_count() > 0 and
                                      self.initial.get_subscription_count() > 0)))

    def stop_process(self):
        if self.process and self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=3)

    def pump(self, seconds=.2):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.01)

    def wait_for(self, predicate, timeout=5.):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end and self.process.poll() is None:
            self.pump(.02)
        if not predicate():
            self.log.seek(0)
            self.fail(f'Adapter expectation timed out: {self.status}\n{self.log.read()}')

    def publish_pose(self, x, z=.249, stamp=None):
        message = Odometry()
        message.header.frame_id = 'map'
        ns = time.time_ns() if stamp is None else int(stamp * 1e9)
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        message.pose.pose.position.x = float(x)
        message.pose.pose.position.y = .05
        message.pose.pose.position.z = float(z)
        message.pose.pose.orientation.w = 1.
        # Odometry is a stream; discovery of the best-effort reader can lag its graph entry.
        for _ in range(5):
            self.odom.publish(message)
            self.pump(.1)

    def set_ready(self, value):
        self.ready.publish(Bool(data=value))
        self.pump()

    def nonempty(self):
        return self.message is not None and self.message.width > 0

    def points(self):
        message = self.message
        offsets = {field.name: field.offset for field in message.fields}
        return [tuple(struct.unpack_from('<f', message.data, start + offsets[name])[0]
                      for name in ('x', 'y', 'z'))
                for start in range(0, len(message.data), message.point_step)]

    def test_stable_epoch_and_relocalization(self):
        self.start()
        self.publish_pose(.5)
        self.assertFalse(self.nonempty(), 'Unlocalized odometry must not freeze a map layer')
        old_stamp = time.time() - 1.
        self.set_ready(True)
        self.publish_pose(.5, stamp=old_stamp)
        self.assertFalse(self.nonempty(), 'Queued odometry from before ready must not freeze a layer')
        self.publish_pose(.5)
        self.wait_for(self.nonempty)
        xs = [p[0] for p in self.points()]
        self.assertGreater(max(xs), 5., 'Global mode must exceed the 1 m local crop')
        self.assertLess(min(xs), .5)
        self.assertLess(max(xs), 6., 'A real 5 cm step must not pass a 4 cm limit')
        frozen = bytes(self.message.data)
        frozen_points = sorted(self.points())
        self.publish_pose(4.5, z=.251)
        self.assertEqual(sorted(self.points()), frozen_points)
        self.publish_pose(10., z=1.249)
        self.reset.publish(Empty())
        self.pump(.3)
        self.assertEqual(bytes(self.message.data), frozen, 'Goal reset must retain the map epoch')

        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        initial.pose.pose.orientation.w = 1.
        self.initial.publish(initial)
        self.wait_for(lambda: self.message is not None and not self.nonempty())
        self.set_ready(True)  # stale old-epoch heartbeat
        self.publish_pose(10., z=1.249)
        self.assertFalse(self.nonempty())
        self.set_ready(False)
        self.set_ready(True)
        self.publish_pose(10., z=1.249)
        self.wait_for(self.nonempty)
        self.assertGreater(min(p[0] for p in self.points()), 8.)
        self.assertNotEqual(bytes(self.message.data), frozen)

        self.set_ready(False)
        self.assertFalse(self.nonempty(), 'Localization loss must invalidate the frozen map')
        self.set_ready(True)
        self.publish_pose(.5)
        self.wait_for(self.nonempty)
        self.assertEqual(sorted(self.points()), frozen_points)

    def test_default_keeps_moving_local_snapshot(self):
        self.start(stable=False)
        self.publish_pose(.5)
        self.wait_for(self.nonempty)
        self.assertLess(max(p[0] for p in self.points()), 1.6)
        previous = bytes(self.message.data)
        self.publish_pose(4.5, z=.251)
        self.wait_for(lambda: self.nonempty() and bytes(self.message.data) != previous)
        self.assertGreater(min(p[0] for p in self.points()), 3.3)


if __name__ == '__main__':
    unittest.main()
