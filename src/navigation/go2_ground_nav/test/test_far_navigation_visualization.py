#!/usr/bin/env python3
"""Pure rendering/isolation regressions; no ROS import, node or DDS participant."""
import ast
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace as Object
import unittest


ROOT = Path(__file__).resolve().parents[4]
SPEC = importlib.util.spec_from_file_location(
    'tested_far_visualization', ROOT / 'scripts/far_navigation_visualization.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def point(**kwargs):
    return Object(**dict({'x': 0., 'y': 0., 'z': 0.}, **kwargs))


def pose():
    return Object(position=point(), orientation=Object(x=0., y=0., z=0., w=1.))


def header():
    return Object(frame_id='map', stamp=Object(sec=10, nanosec=123))


def path(**kwargs):
    return Object(**dict({'header': header(), 'poses': []}, **kwargs))


class Marker:
    ADD, DELETEALL, ARROW, CUBE_LIST, LINE_STRIP = 0, 3, 0, 6, 4

    def __init__(self, **kwargs):
        self.pose, self.scale, self.color, self.points = pose(), point(), Object(r=0., g=0., b=0., a=0.), []
        self.__dict__.update(kwargs)


MESSAGES = Object(Point=point, PoseStamped=lambda **kw: Object(**kw), Path=path,
                  Marker=Marker, MarkerArray=lambda **kw: Object(**kw))


def odometry(x=4., y=3., z=1.2, yaw=math.pi/2):
    result = Object(header=header(), pose=Object(pose=pose()))
    result.pose.pose.position = point(x=x, y=y, z=z)
    result.pose.pose.orientation.z = math.sin(yaw/2)
    result.pose.pose.orientation.w = math.cos(yaw/2)
    return result


def bridge_method(name):
    # Execute the actual fast callback without importing/constructing a ROS
    # Node. This exercises its dispatch and freshness updates, not a copy.
    source = ROOT / 'scripts/pcd_far_real_bridge.py'
    definition = next(node for node in ast.parse(source.read_text()).body
                      if isinstance(node, ast.ClassDef) and node.name == 'FarRealBridge')
    method = next(node for node in definition.body
                  if isinstance(node, ast.FunctionDef) and node.name == name)
    module = ast.Module(body=[method], type_ignores=[])
    namespace = {'math': math, 'time': Object(monotonic=lambda: 50.)}
    exec(compile(ast.fix_missing_locations(module), str(source), 'exec'), namespace)
    return namespace[name]


class VisualizationTests(unittest.TestCase):
    def setUp(self):
        self.paths, self.robots, self.grids = [], [], []
        self.visual = MODULE.FarNavigationVisualization(
            MESSAGES, .85, .30, .20, .30,
            self.paths.append, self.robots.append, self.grids.append)

    def test_body_offset_ring_arrow_and_source_odometry_preserved(self):
        msg = odometry()
        self.visual.on_odometry(msg, 10.)
        p = self.paths[-1].poses[-1].pose.position
        self.assertAlmostEqual(p.x, 4.20)
        self.assertAlmostEqual(p.y, 2.70)
        self.assertEqual(msg.pose.pose.position.x, 4.)
        self.assertEqual(self.paths[-1].header.stamp.nanosec, 123)
        ring, arrow = self.robots[-1].markers
        self.assertEqual((ring.ns, ring.id, ring.type), ('live_robot', 0, Marker.LINE_STRIP))
        self.assertEqual(len(ring.points), 49)
        self.assertAlmostEqual(ring.points[0].x, 4.50)
        self.assertAlmostEqual(ring.points[0].z, .41)
        self.assertAlmostEqual(arrow.points[1].y, 3.15)
        self.assertEqual((ring.color.r, ring.color.g, ring.color.b, ring.color.a), (.2, .8, 1., .9))

    def test_grid_preserves_each_obstacle_free_cell_and_applies_origin_once(self):
        self.visual.on_odometry(odometry(), 10.)
        origin = pose()
        origin.position = point(x=10., y=-4., z=.2)
        origin.orientation.z = origin.orientation.w = math.sqrt(.5)
        grid = Object(header=header(), info=Object(width=3, height=2, resolution=.1, origin=origin),
                      data=[100, 0, -1, 51, 0, 49])
        self.visual.on_grid(grid, 10.)
        obstacles, free = self.grids[-1].markers
        self.assertIs(obstacles.pose, origin)
        self.assertEqual([(p.x, p.y) for p in obstacles.points], [(.05, .05), (.05, .15000000000000002)])
        self.assertEqual(len(free.points), 2)
        self.assertEqual((obstacles.color.r, obstacles.color.a), (1., .60))
        self.assertEqual((free.color.g, free.color.a), (.7, .16))
        self.assertAlmostEqual(obstacles.points[0].z, .18)
        # A 90-degree grid origin rotates this local cell to (9.95, -3.95).
        self.assertAlmostEqual(origin.position.x-obstacles.points[0].y, 9.95)
        self.assertAlmostEqual(origin.position.y+obstacles.points[0].x, -3.95)
        grid.data = [-1] * 6
        self.visual.on_grid(grid, 11.)
        self.assertTrue(all(not marker.points for marker in self.grids[-1].markers))

    def test_existing_render_throttle_does_not_freeze_pose_height(self):
        self.visual.on_odometry(odometry(), 10.)
        self.visual.on_odometry(odometry(z=1.4), 10.1)
        self.assertEqual(len(self.paths), 1)
        self.assertEqual(self.visual.pose_z, 1.4)
        self.visual.on_odometry(odometry(), 10.21)
        self.assertEqual(len(self.paths), 2)

    def test_reset_clears_only_visual_history(self):
        self.visual.on_odometry(odometry(), 10.)
        stamp = Object(sec=20, nanosec=45)
        self.visual.reset(stamp)
        self.assertEqual(len(self.visual.trajectory), 0)
        self.assertEqual(self.robots[-1].markers[0].action, Marker.DELETEALL)
        self.assertEqual(self.grids[-1].markers[0].action, Marker.DELETEALL)
        self.assertEqual(self.paths[-1].poses, [])
        self.assertIs(self.paths[-1].header.stamp, stamp)
        self.visual.on_odometry(odometry(), 11.)
        self.assertEqual(len(self.paths[-1].poses), 1)

    def test_invalid_odometry_does_not_draw_or_update_height(self):
        invalid = odometry()
        invalid.header.frame_id = 'camera_init'
        self.visual.on_odometry(invalid, 10.)
        invalid = odometry(x=float('nan'))
        self.visual.on_odometry(invalid, 11.)
        self.assertEqual(self.paths, [])
        self.assertEqual(self.visual.pose_z, 0.)

    def test_external_bridge_updates_navigation_freshness_without_rendering(self):
        bridge = Object(visualization=None, pose_z=0., odom_time=0.)
        callback = bridge_method('on_odom')
        callback(bridge, odometry(z=1.25))
        self.assertEqual((bridge.pose_z, bridge.odom_time), (1.25, 50.))
        # A marker payload is not even inspected on the external-process path.
        bridge_method('on_grid')(bridge, object())
        invalid = odometry()
        invalid.header.frame_id = 'camera_init'
        callback(bridge, invalid)
        self.assertEqual((bridge.pose_z, bridge.odom_time), (1.25, 50.))

    def test_default_inline_bridge_uses_same_renderer(self):
        bridge = Object(visualization=self.visual, pose_z=0., odom_time=0.)
        bridge_method('on_odom')(bridge, odometry())
        self.assertEqual((bridge.pose_z, bridge.odom_time), (1.2, 50.))
        self.assertEqual(len(self.paths), 1)
        self.assertAlmostEqual(self.paths[-1].poses[-1].pose.position.x, 4.20)


if __name__ == '__main__':
    unittest.main()
