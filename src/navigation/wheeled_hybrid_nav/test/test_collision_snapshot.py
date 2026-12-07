#!/usr/bin/env python3
"""Exercise ROS callback ordering without spinning or publishing any motion."""
import os
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

os.environ['ROS_DOMAIN_ID'] = '191'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import GridCells, OccupancyGrid
from std_msgs.msg import Empty
from hybrid_follower import HybridFollowerNode


class SnapshotTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = HybridFollowerNode()
        # Callback tests never send even a raw motion request over DDS.
        self.node.command_pub = Mock()
        self.node.maneuver_pub = Mock()
        self.node.replan_pub = Mock()

    def tearDown(self):
        self.node.destroy_node()

    @staticmethod
    def grid(stamp):
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp.sec = stamp
        grid.info.width = grid.info.height = 10
        grid.info.resolution = 0.1
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * 100
        return grid

    @staticmethod
    def obstacles(stamp, x):
        obstacles = GridCells()
        obstacles.header.frame_id = 'map'
        obstacles.header.stamp.sec = stamp
        obstacles.cell_width = obstacles.cell_height = 0.6
        obstacles.cells = [Point(x=x, y=0.5)]
        return obstacles

    def test_ordered_pairs_never_mix_geometry(self):
        self.node.on_obstacles(self.obstacles(1, 0.1))
        self.assertIsNone(self.node.costmap)
        self.node.on_grid(self.grid(1))
        first = self.node.costmap
        self.assertTrue(first.precise_geometry)
        self.assertFalse(first.free(0.15, 0.5))
        self.assertTrue(first.free(0.85, 0.5))
        self.node.on_grid(self.grid(2))
        self.assertIs(self.node.costmap, first)
        self.node.on_obstacles(self.obstacles(2, 0.9))
        second = self.node.costmap
        self.assertIsNot(second, first)
        self.assertTrue(second.free(0.15, 0.5))
        self.assertFalse(second.free(0.85, 0.5))
        self.node.on_obstacles(self.obstacles(1, 0.1))
        self.node.on_grid(self.grid(1))
        self.assertIs(self.node.costmap, second)

    def test_empty_confirmed_obstacles_replaces_previous_geometry(self):
        self.node.on_grid(self.grid(1))
        self.node.on_obstacles(self.obstacles(1, 0.1))
        empty = self.obstacles(2, 0.1)
        empty.cells = []
        self.node.on_obstacles(empty)
        self.node.on_grid(self.grid(2))
        self.assertTrue(self.node.costmap.free(0.15, 0.5))

    def test_precise_supported_inflation_waits_for_matching_obstacles(self):
        grid = self.grid(1)
        grid.data = [100] * 100
        self.node.on_grid(grid)
        self.assertIsNone(self.node.costmap)
        self.node.on_obstacles(self.obstacles(2, .9))
        self.assertIsNone(self.node.costmap)
        self.node.on_obstacles(self.obstacles(1, .9))
        installed = self.node.costmap
        self.assertTrue(installed.precise_geometry)
        self.assertTrue(installed.free(.15, .5))
        self.assertFalse(installed.free(.85, .5))
        self.assertTrue(installed.segment_free((.15, .5), (.5, .5)))
        self.assertFalse(installed.segment_free((.15, .5), (.85, .5)))
        # A delayed matching successor still installs atomically, never mixing circles.
        self.node.on_grid(self.grid(2))
        self.assertEqual(self.node.map_stamp_ns, 2000000000)

    def test_precise_empty_snapshot_never_certifies_unknown_ground(self):
        self.node.allow_unknown = True
        grid = self.grid(1)
        grid.data = [100] * 100
        grid.data[5 * 10 + 4] = -1
        empty = self.obstacles(1, .1)
        empty.cells = []
        self.node.on_obstacles(empty)
        self.assertIsNone(self.node.costmap)
        self.node.on_grid(grid)
        self.assertTrue(self.node.costmap.free(.15, .55))
        self.assertFalse(self.node.costmap.free(.45, .55))
        self.assertFalse(self.node.costmap.segment_free((.15, .55), (.85, .55)))

    def published_maneuver(self, result):
        self.node.publish(result)
        return list(self.node.maneuver_pub.publish.call_args.args[0].data)

    def test_maneuver_feedback_uses_route_stamp_and_exact_phase_indices(self):
        core = self.node.core
        stamp = 1792824063628958608
        core.set_path([(0.,0.,0.),(-.31,0.,0.),(1.,0.,0.)],stamp)
        self.assertEqual(self.published_maneuver(core.step((0.,0.,0.),.03)),
                         [stamp,0,1])
        core.set_path([(0.,0.,0.),(1.,0.,0.),(1.,0.,math.pi/2),
                       (1.,-1.,math.pi/2),(1.,0.,math.pi/2)],stamp+1)
        # New forward phase first brakes the previous reverse command.
        core.stop()
        self.assertEqual(self.published_maneuver(core.step((0.,0.,0.),.03)),[])
        self.assertEqual(self.published_maneuver(core.step((1.,0.,0.),.03)),
                         [stamp+1,1,2])
        self.assertEqual(self.published_maneuver(core.step((1.,0.,math.pi/2),.03)),
                         [stamp+1,2,3])
        self.assertEqual(self.published_maneuver(core.step((1.,-1.,math.pi/2),.03)),[])

    def test_reverse_cusp_alignment_remains_active_until_it_finishes(self):
        core = self.node.core
        stamp = 1792824063628958608
        core.set_path([(0.,0.,0.),(-.31,0.,.2),(1.,0.,.2)],stamp)
        # Translation has arrived, but the real body has yet to match cusp yaw.
        result = core.step((-.31,0.,0.),.03)
        self.assertEqual(result.phase,'CUSP_ALIGN')
        self.assertEqual(self.published_maneuver(result),[stamp,0,1])
        for _ in range(10):
            result = core.step((-.31,0.,.2),.03)
            feedback = self.published_maneuver(result)
            if result.phase == 'CUSP_STOP':
                break
            self.assertEqual(feedback,[stamp,0,1])
        self.assertEqual(result.phase,'CUSP_STOP')
        self.assertEqual(feedback,[])

    def test_maneuver_feedback_clears_on_finish_reset_and_forced_replan(self):
        core = self.node.core
        stamp = 1792824063628958608
        route = [(0.,0.,0.),(-.31,0.,0.)]
        core.set_path(route,stamp)
        self.assertEqual(self.published_maneuver(core.step((0.,0.,0.),.03)),
                         [stamp,0,1])
        self.assertEqual(self.published_maneuver(core.step((-.31,0.,0.),.03)),[])
        self.assertTrue(core.finished)
        core.reset()
        core.set_path(route,stamp+1)
        result = core.step((1.,1.,0.),.03)
        self.assertTrue(result.replan)
        self.assertEqual(self.published_maneuver(result),[])
        core.reset()
        core.set_path(route,stamp+2)
        self.assertEqual(self.published_maneuver(core.step((0.,0.,0.),.03)),
                         [stamp+2,0,1])
        self.node.on_reset(Empty())
        self.assertEqual(list(self.node.maneuver_pub.publish.call_args.args[0].data),[])


if __name__ == '__main__':
    unittest.main()
