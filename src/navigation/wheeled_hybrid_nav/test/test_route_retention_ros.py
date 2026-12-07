#!/usr/bin/env python3
"""Exercise the real planner's maneuver feedback on an isolated synthetic map.

No follower, velocity publisher, bridge, or hardware process is started.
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

os.environ['ROS_DOMAIN_ID'] = '194'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import GridCells, Odometry, Path as NavPath
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Empty, String, UInt64MultiArray


def stamp(message):
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(time.time_ns(), 10**9)


def cloud(points):
    message = PointCloud2()
    message.header.frame_id = 'map'
    stamp(message)
    message.height, message.width = 1, len(points)
    message.fields = [PointField(name=name, offset=4*i,
                                datatype=PointField.FLOAT32, count=1)
                      for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    message.point_step, message.row_step = 16, 16*len(points)
    message.is_dense = True
    message.data = b''.join(struct.pack('<ffff', *point) for point in points)
    return message


class RouteRetentionROS(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        default = (Path(__file__).resolve().parents[4] / 'install_hybrid' /
                   'wheeled_hybrid_nav/lib/wheeled_hybrid_nav/hybrid_planner')
        cls.executable = os.environ.get('HYBRID_PLANNER_EXEC', str(default))
        if not os.path.isfile(cls.executable):
            raise RuntimeError('Set HYBRID_PLANNER_EXEC to the built hybrid_planner')
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('synthetic_route_retention_test')
        self.addCleanup(self.node.destroy_node)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.terrain = self.node.create_publisher(
            PointCloud2, '/far_pcd_terrain_adapter/terrain_cloud', latched)
        self.shared = self.node.create_publisher(PointCloud2, '/go2_ground_nav/shared_obstacles', 10)
        self.odom = self.node.create_publisher(Odometry, '/state_estimation', 10)
        self.ready = self.node.create_publisher(Bool, '/localization_ready', 10)
        self.goal = self.node.create_publisher(PointStamped, '/go2_ground_nav/clicked_goal', 10)
        self.maneuver = self.node.create_publisher(UInt64MultiArray, '/hybrid_astar/active_maneuver', 2)
        self.replan = self.node.create_publisher(Empty, '/hybrid_astar/replan', 10)
        self.path, self.circles, self.status = None, None, ''
        self.path_history = []
        self.feedback = None
        self.node.create_subscription(NavPath, '/hybrid_astar/path', self.on_path, latched)
        self.node.create_subscription(GridCells, '/hybrid_astar/collision_obstacles', self.on_circles, latched)
        self.node.create_subscription(String, '/hybrid_astar/status', self.on_status, 10)
        self.node.create_timer(.1, self.publish_inputs)
        self.log = tempfile.TemporaryFile(mode='w+')
        self.addCleanup(self.log.close)
        args = [self.executable, '--ros-args']
        parameters = {'resolution': '0.05', 'planning_radius': '0.28',
                      'sensor_offset_x': '0.0', 'sensor_offset_y': '0.0',
                      'visibility.enabled': 'false', 'allow_reverse': 'false',
                      'allow_spin_in_place': 'true', 'reverse_penalty': '100.0',
                      'spin_penalty': '1.0'}
        for name, value in parameters.items():
            args += ['-p', name + ':=' + value]
        self.process = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT,
                                        start_new_session=True)
        self.addCleanup(self.stop_process)
        self.wait_for(lambda: all(p.get_subscription_count() > 0 for p in
            (self.terrain,self.shared,self.odom,self.ready,self.goal,self.maneuver,self.replan)))
        self.terrain.publish(cloud([(i/10.,j/10.,0.,0.)
                                     for i in range(-30,31) for j in range(-30,31)]))
        self.wait_for(lambda: self.circles is not None)
        self.start_spin_route()

    def stop_process(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=3)

    def on_path(self, message):
        self.path = message
        self.path_history.append((self.path_stamp(), len(message.poses)))

    def on_circles(self, message):
        self.circles = message

    def on_status(self, message):
        self.status = message.data

    def publish_inputs(self):
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id = 'map', 'body'
        stamp(odom)
        odom.pose.pose.orientation.w = 1.
        self.odom.publish(odom)
        self.ready.publish(Bool(data=True))
        if self.feedback is not None:
            self.maneuver.publish(UInt64MultiArray(data=self.feedback))

    def pump(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=max(0.,min(.02,end-time.monotonic())))

    def wait_for(self, predicate, timeout=6.):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end and self.process.poll() is None:
            self.pump(.02)
        if not predicate():
            self.log.seek(0)
            self.fail('Planner expectation timed out; status={}\n{}'.format(self.status,self.log.read()))

    def path_stamp(self):
        return (0 if self.path is None else
                self.path.header.stamp.sec*10**9 + self.path.header.stamp.nanosec)

    def select_goal(self, x, y):
        message = PointStamped()
        message.header.frame_id = 'map'
        stamp(message)
        message.point.x, message.point.y = x, y
        self.goal.publish(message)

    def start_spin_route(self):
        self.feedback = None
        self.shared.publish(cloud([]))
        self.wait_for(lambda: self.circles is not None and not self.circles.cells)
        previous = self.path_stamp()
        self.select_goal(-2.,0.)
        self.wait_for(lambda: self.path_stamp() != previous and self.path is not None and
                             len(self.path.poses) > 2)
        poses = self.path.poses
        start = poses[0].pose.position
        end = 0
        for i, pose in enumerate(poses[1:],1):
            if math.hypot(pose.pose.position.x-start.x,pose.pose.position.y-start.y) > 1e-6:
                break
            end = i
        self.assertGreater(end,0,'Fixture must begin with in-place rotation')
        self.assertLess(end,len(poses)-1,'Fixture must translate after the turn')
        self.original_stamp = self.path_stamp()
        self.valid_feedback = [self.original_stamp,0,end]

    def protect_and_block_tail(self):
        self.feedback = self.valid_feedback
        self.wait_for(lambda: 'retain_reason=MANEUVER_RETAINED' in self.status)
        self.shared.publish(cloud([(-1.5,0.,.5,1.)]))
        self.wait_for(lambda: self.circles is not None and any(
            abs(p.x+1.5)<.001 and abs(p.y)<.001 for p in self.circles.cells))
        # Several planner ticks must keep the original route while its distant
        # straight segment is blocked, provided the current spin remains clear.
        self.pump(.8)
        self.assertEqual(self.path_stamp(),self.original_stamp)
        self.assertIn('retain_reason=MANEUVER_RETAINED',self.status)

    def test_fresh_matching_feedback_retains_until_heartbeat_expires(self):
        self.protect_and_block_tail()
        self.feedback = None
        self.wait_for(lambda: self.path_stamp() != self.original_stamp)

    def test_costmap_rebuild_cannot_expire_queued_maneuver_feedback(self):
        # Repeated ground samples preserve geometry but exercise the real C++
        # work and executor. Prepare buffers before enabling maneuver feedback.
        updates = []
        for repeat in (128,512):
            message = cloud([(i/10.,j/10.,0.,0.)
                             for i in range(-30,31) for j in range(-30,31)])
            message.data *= repeat
            message.width *= repeat
            message.row_step = message.width*message.point_step
            updates.append(message)
        self.protect_and_block_tail()
        crossed_timeout = False
        for message in updates:
            stamp(message)
            sent = message.header.stamp.sec*10**9+message.header.stamp.nanosec
            self.terrain.publish(message)
            def rebuilt():
                return (self.circles is not None and
                        self.circles.header.stamp.sec*10**9+
                        self.circles.header.stamp.nanosec > sent)
            self.wait_for(rebuilt,timeout=15.)
            latency = (self.circles.header.stamp.sec*10**9+
                       self.circles.header.stamp.nanosec-sent)*1e-9
            crossed_timeout |= latency > .35
            print('maneuver rebuild: points={} publish_to_snapshot_ms={:.1f} '
                  'crossed_350ms={}'.format(message.width,latency*1000,latency>.35),flush=True)
            # Observe the next timer too: freezing the first tick's clock alone
            # used to expire feedback in an immediate overdue timer callback.
            self.pump(.6)
            self.assertEqual(self.path_stamp(),self.original_stamp)
            self.assertIn('retain_reason=MANEUVER_RETAINED',self.status)
            if crossed_timeout:
                break
        if not crossed_timeout:
            print('Hardware completed both fixtures within 350ms; CPU-contention '
                  'overrun coverage is recorded by the separate real-map replay.',flush=True)
        # Processing time is not a new lease: actually missing feedback must
        # still invalidate the protected maneuver and its blocked remainder.
        self.feedback = None
        self.wait_for(lambda: self.path_stamp() != self.original_stamp)

    def test_empty_wrong_route_and_invalid_indices_cannot_protect_old_path(self):
        for case in ('empty','wrong_route','out_of_bounds','wrong_size'):
            with self.subTest(case=case):
                if case != 'empty':
                    self.start_spin_route()
                self.protect_and_block_tail()
                values = {'empty':[], 'wrong_route':[self.original_stamp+1,0,self.valid_feedback[2]],
                          'out_of_bounds':[self.original_stamp,0,len(self.path.poses)],
                          'wrong_size':[self.original_stamp,0]}
                self.feedback = values[case]
                self.wait_for(lambda: self.path_stamp() != self.original_stamp)

    def test_current_center_obstacle_overrides_valid_feedback(self):
        self.protect_and_block_tail()
        self.shared.publish(cloud([(-1.5,0.,.5,1.),(0.,0.,.5,1.)]))
        self.wait_for(lambda: self.status.startswith('START_OCCUPIED_OR_OUTSIDE_SUPPORT'))
        self.assertFalse(self.path.poses)
        self.assertNotEqual(self.path_stamp(),self.original_stamp)

    def test_new_goal_overrides_valid_feedback(self):
        self.protect_and_block_tail()
        self.select_goal(0.,2.)
        self.wait_for(lambda: self.path_stamp() != self.original_stamp and bool(self.path.poses))
        end = self.path.poses[-1].pose.position
        self.assertLess(math.hypot(end.x,end.y-2.),.2)

    def test_explicit_replan_overrides_valid_feedback(self):
        self.protect_and_block_tail()
        self.replan.publish(Empty())
        self.wait_for(lambda: self.path_stamp() != self.original_stamp)

    def test_detour_replanning_waits_for_maneuver_and_throttles_unsuccessful_retry(self):
        wall = [(-1., j/10., .5, 1.) for j in range(-14,15)]
        self.shared.publish(cloud(wall))
        self.wait_for(lambda: len(self.circles.cells) == len(wall))
        self.wait_for(lambda: self.path_stamp() != self.original_stamp and
                      self.path is not None and len(self.path.poses) > 2 and
                      'retain_reason=PATH_RETAINED' in self.status)
        points = [p.pose.position for p in self.path.poses]
        old_length = sum(math.hypot(b.x-a.x,b.y-a.y) for a,b in zip(points,points[1:]))
        self.assertGreater(old_length,3.5,'Fixture needs a detour at least 1.5 m longer')
        original = self.path_stamp()
        turn_end = 0
        for i, point in enumerate(points[1:],1):
            if math.hypot(point.x-points[0].x,point.y-points[0].y) > 1e-6:
                break
            turn_end = i
        self.assertGreater(turn_end,0,'Detour fixture must start with an in-place turn')
        self.feedback = [original,0,turn_end]
        self.wait_for(lambda: 'retain_reason=MANEUVER_RETAINED' in self.status)
        history_begin = len(self.path_history)

        # A tempting shortcut must not interrupt the currently executing turn.
        self.shared.publish(cloud([]))
        self.wait_for(lambda: not self.circles.cells)
        self.pump(1.3)
        self.assertEqual(self.path_stamp(),original)
        self.assertIn('retain_reason=MANEUVER_RETAINED',self.status)
        self.feedback = None
        self.wait_for(lambda: 'retain_reason=PATH_RETAINED' in self.status)
        self.pump(.45)
        self.assertEqual(self.path_stamp(),original,
                         'Protected clear time must not count toward the new shortcut lease')

        # Restore the obstruction before the one-second detour qualification.
        # A full search with no better route must retain the usable old route.
        self.shared.publish(cloud(wall))
        self.wait_for(lambda: len(self.circles.cells) == len(wall))
        initial_ms = next(item for item in self.status.split() if item.startswith('plan_ms='))
        self.wait_for(lambda: initial_ms not in self.status.split(),timeout=3.)
        self.assertEqual(self.path_stamp(),original)
        retry_ms = next(item for item in self.status.split() if item.startswith('plan_ms='))
        self.pump(2.)
        self.assertIn(retry_ms,self.status.split(),
                      'An unsuccessful optimization must not be repeated every planner tick')
        self.assertEqual(self.path_stamp(),original)

        # Once the obstruction is removed, the next permitted search may improve it.
        self.shared.publish(cloud([]))
        self.wait_for(lambda: not self.circles.cells)
        self.pump(.45)
        self.assertEqual(self.path_stamp(),original)
        self.wait_for(lambda: self.path_stamp() != original and bool(self.path.poses),timeout=4.)
        points = [p.pose.position for p in self.path.poses]
        new_length = sum(math.hypot(b.x-a.x,b.y-a.y) for a,b in zip(points,points[1:]))
        self.assertLessEqual(new_length,2.1)
        self.assertGreater(old_length-new_length,1.5)
        self.assertTrue(all(count > 0 for _,count in self.path_history[history_begin:]),
                        'A still-valid route must be replaced atomically without an empty path')
        print('replanned detour: {:.3f} m -> {:.3f} m; maneuver and retry delay retained'.format(
              old_length,new_length),flush=True)

    def test_clear_with_small_length_saving_keeps_current_route(self):
        self.shared.publish(cloud([(1.,0.,.5,1.)]))
        self.wait_for(lambda: len(self.circles.cells) == 1)
        self.select_goal(2.,0.)
        self.wait_for(lambda: self.path is not None and bool(self.path.poses) and
                      abs(self.path.poses[-1].pose.position.x-2.) < .2 and
                      'retain_reason=PATH_RETAINED' in self.status)
        points = [p.pose.position for p in self.path.poses]
        length = sum(math.hypot(b.x-a.x,b.y-a.y) for a,b in zip(points,points[1:]))
        self.assertGreater(length,2.05,'Fixture must have a real, small detour')
        self.assertLess(length,3.5,'Fixture saving must remain below the 1.5 m threshold')
        original = self.path_stamp()
        self.shared.publish(cloud([]))
        self.wait_for(lambda: not self.circles.cells)
        self.pump(1.6)
        self.assertEqual(self.path_stamp(),original)
        self.assertIn('retain_reason=PATH_RETAINED',self.status)

    def test_replanning_shortens_detour_while_direct_goal_stays_blocked(self):
        wall = [(-1., j/10., .5, 1.) for j in range(-20,21)]
        self.shared.publish(cloud(wall))
        self.wait_for(lambda: len(self.circles.cells) == len(wall))
        self.wait_for(lambda: self.path_stamp() != self.original_stamp and
                      self.path is not None and len(self.path.poses) > 2 and
                      'retain_reason=PATH_RETAINED' in self.status)
        old = [(p.pose.position.x,p.pose.position.y) for p in self.path.poses]
        old_length = sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(old,old[1:]))
        self.assertGreater(old_length,5.5,'Fixture needs a substantial retained detour')
        original = self.path_stamp()
        history_begin = len(self.path_history)

        # Keep a real obstacle directly between the stationary body and goal.
        # A new full search must still go around it while reaching the same goal.
        self.shared.publish(cloud([(-1.,0.,.5,1.)]))
        self.wait_for(lambda: len(self.circles.cells) == 1 and
                      abs(self.circles.cells[0].x+1.) < 1e-6 and
                      abs(self.circles.cells[0].y) < 1e-6)
        self.pump(.45)
        self.assertEqual(self.path_stamp(),original)
        self.wait_for(lambda: self.path_stamp() != original and bool(self.path.poses),timeout=5.)
        new = [(p.pose.position.x,p.pose.position.y) for p in self.path.poses]
        new_length = sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(new,new[1:]))
        self.assertGreater(old_length-new_length,1.5)
        self.assertLessEqual(math.hypot(new[-1][0]+2.,new[-1][1]),.2)
        self.assertEqual(len(self.circles.cells),1)
        # A short route is insufficient if it cheats through the retained point.
        for a,b in zip(new,new[1:]):
            dx,dy = b[0]-a[0],b[1]-a[1]
            denominator = dx*dx+dy*dy
            t = (max(0.,min(1.,((-1.-a[0])*dx-a[1]*dy)/denominator))
                 if denominator > 1e-12 else 0.)
            self.assertGreaterEqual(math.hypot(a[0]+t*dx+1.,a[1]+t*dy),.28-1e-6)
        self.assertTrue(all(count > 0 for _,count in self.path_history[history_begin:]))
        print('replanned detour with blocked goal chord: {:.3f} m -> {:.3f} m'.format(
              old_length,new_length),flush=True)


if __name__ == '__main__':
    unittest.main(verbosity=2)
