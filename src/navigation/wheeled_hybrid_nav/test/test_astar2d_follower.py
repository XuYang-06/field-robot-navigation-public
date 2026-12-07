#!/usr/bin/env python3
"""Closed-loop checks of the forward SE(2) contract emitted by 2D A*.

LOS-simplified straight legs keep one heading. A retained corner repeats its
XY with the next leg's heading; the follower already treats that as a spin.
These fixtures test execution, while planner-core tests test LOS/conversion.
No ROS, bridge, or hardware process is started.
"""
from collections import deque
from dataclasses import replace
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from follower_core import Command, FollowerConfig, GridMap, HybridFollower, wrap
from test_follower import integrate


def supported_grid(free):
    resolution, origin, size = .05, -.5, 71
    data = [0 if free(origin+(x+.5)*resolution, origin+(y+.5)*resolution) else 100
            for y in range(size) for x in range(size)]
    return GridMap(size, size, resolution, origin, origin, data)


class AStar2DFollowerTests(unittest.TestCase):
    @staticmethod
    def corner_fixture(route=None):
        follower = HybridFollower(FollowerConfig(max_speed=.2, max_yaw_rate=.3,
            max_spin_yaw_rate=.45, max_acceleration=.25, max_yaw_acceleration=.5,
            lookahead=.25, min_spin_command_yaw_rate=.15))
        follower.set_path(route or [(0.,0.,0.),(1.2,0.,0.),(1.2,0.,math.pi/2),
                                    (1.2,2.,math.pi/2)], 1)
        return follower, GridMap(140,140,.05,-2.5,-2.5,[0]*19600)

    @staticmethod
    def place_in_spin(follower, index, pose, remaining=0.):
        follower._phase_index = index
        follower._phase_start_progress = sum(p['length'] for p in follower._phases[:index])
        follower.progress = follower._phase_start_progress
        follower._phase_follower = None
        follower._spin_remaining = remaining
        follower._spin_last_yaw = pose[2]
        follower.speed = follower.yaw_rate = 0.

    def test_near_corner_lateral_error_replans_before_chasing_old_vertex(self):
        follower, grid = self.corner_fixture()
        output = follower.step((1.1,.08,0.), 1./30, grid)
        self.assertEqual(output.status, 'REPLAN_CORNER_APPROACH')
        self.assertTrue(output.replan)
        self.assertEqual((output.speed,output.yaw_rate),(0.,0.))
        self.assertEqual(follower._phase_index,0)

    def test_completed_internal_spin_replans_from_shifted_actual_position(self):
        follower, grid = self.corner_fixture()
        pose = (1.28,.06,math.pi/2)
        self.place_in_spin(follower,1,pose)
        output = follower.step(pose,1./30,grid)
        self.assertEqual(output.status,'REPLAN_AFTER_TURN')
        self.assertTrue(output.replan)
        self.assertEqual((output.speed,output.yaw_rate),(0.,0.))
        self.assertEqual(follower._phase_index,1)

    def test_corner_replan_does_not_interrupt_an_unfinished_or_braking_spin(self):
        pose = (1.28,.06,.5)
        for remaining, yaw in ((1.,0.), (0.,.10)):
            with self.subTest(remaining=remaining,yaw=yaw):
                follower, grid = self.corner_fixture()
                self.place_in_spin(follower,1,pose,remaining)
                follower.yaw_rate = yaw
                output = follower.step(pose,1./30,grid)
                self.assertFalse(output.replan)
                self.assertEqual(output.phase,'SPIN')
                self.assertEqual(output.speed,0.)

    def test_aligned_small_error_and_distant_corner_keep_tracking(self):
        for pose in ((1.1,0.,0.),(1.1,.03,0.),(.8,.08,0.)):
            with self.subTest(pose=pose):
                follower, grid = self.corner_fixture()
                output = follower.step(pose,1./30,grid)
                self.assertEqual(output.status,'TRACKING')
                self.assertFalse(output.replan)
        follower, _ = self.corner_fixture()
        self.assertFalse(follower.step((1.1,.08,0.),1./30).replan,
                         'Corner reconstruction requires an available collision map')

    def test_spin_displacement_along_next_segment_is_not_an_unnecessary_replan(self):
        for pose in ((1.2,.10,math.pi/2),(1.22,.015,math.pi/2)):
            with self.subTest(pose=pose):
                follower, grid = self.corner_fixture()
                self.place_in_spin(follower,1,pose)
                output = follower.step(pose,1./30,grid)
                self.assertEqual(output.phase,'CUSP_STOP')
                self.assertFalse(output.replan)
                self.assertFalse(follower.step(pose,1./30,grid).replan)

    def test_corner_replan_excludes_initial_spin_reverse_and_multiturn(self):
        initial = [(0.,0.,0.),(0.,0.,math.pi/2),(0.,2.,math.pi/2)]
        reverse = [(0.,0.,0.),(-1.2,0.,0.),(-1.2,0.,math.pi/2),(-1.2,2.,math.pi/2)]
        winding = [(0.,0.,0.),(1.2,0.,0.)]
        winding += [(1.2,0.,i*3*math.pi/2/18)for i in range(1,19)]
        winding += [(1.2,-2.,-math.pi/2)]
        for route,index,pose in ((initial,0,(.08,.06,math.pi/2)),
                                 (reverse,1,(-1.28,.06,math.pi/2)),
                                 (winding,1,(1.28,.06,-math.pi/2))):
            with self.subTest(index=index,pose=pose):
                follower, grid = self.corner_fixture(route)
                self.place_in_spin(follower,index,pose)
                output = follower.step(pose,1./30,grid)
                self.assertFalse(output.replan)
                self.assertEqual(output.phase,'CUSP_STOP')
        for route,pose in ((reverse,(-1.1,.08,0.)),(winding,(1.1,.08,0.))):
            follower,grid = self.corner_fixture(route)
            self.assertFalse(follower.step(pose,1./30,grid).replan)

    def test_corner_replan_preserves_real_collision_stop_precedence(self):
        for spin in (False,True):
            with self.subTest(spin=spin):
                follower,_ = self.corner_fixture()
                pose = (1.28,.06,math.pi/2) if spin else (1.1,.08,0.)
                if spin:self.place_in_spin(follower,1,pose)
                blocked = GridMap(100,100,.05,-1.,-1.,[0]*10000,
                    obstacle_points=[pose[:2]],planning_radius=.26,precise_geometry=True)
                output = follower.step(pose,1./30,blocked)
                self.assertEqual(output.status,'REPLAN_PATH_BLOCKED')
                self.assertEqual((output.speed,output.yaw_rate),(0.,0.))

    def test_fresh_route_after_corner_replan_uses_actual_pose_without_backtracking(self):
        follower,grid = self.corner_fixture()
        pose,goal = (1.1,.08,0.),(1.2,2.)
        self.assertEqual(follower.step(pose,1./30,grid).status,'REPLAN_CORNER_APPROACH')
        self.assertEqual(follower.step(pose,1./30,grid).status,'WAIT_REPLAN')
        heading = math.atan2(goal[1]-pose[1],goal[0]-pose[0])
        follower.set_path([pose,(*pose[:2],heading),(*goal,heading)],2)
        self.assertFalse(follower.replan_pending)
        last_progress = 0.
        for _ in range(1800):
            output = follower.step(pose,1./30,grid)
            self.assertFalse(output.replan,output.status)
            self.assertGreaterEqual(follower.progress+1e-9,last_progress)
            last_progress = follower.progress
            next_pose = integrate(pose,output,1./30)
            self.assertTrue(grid.segment_free(pose,next_pose))
            self.assertGreaterEqual(next_pose[1],.08-1e-9,'Fresh route must not return to the old corner y=0')
            pose = next_pose
            if output.status=='GOAL_REACHED':break
        self.assertEqual(output.status,'GOAL_REACHED')
        self.assertLessEqual(math.dist(pose[:2],goal),follower.config.goal_tolerance)

    def follow(self, route, grid, pose=None, yaw_gain=1., delay=0):
        cfg = FollowerConfig(max_speed=.35, max_yaw_rate=.6,
            max_acceleration=.4, max_deceleration=.6, max_yaw_acceleration=.8,
            lookahead=.30, max_lookahead=.55, minimum_lookahead=.06,
            goal_tolerance=.12, max_path_deviation=.30)
        follower = HybridFollower(cfg)
        follower.set_path(route, 1)
        pose = route[0] if pose is None else pose
        feedback = deque([pose]*(delay+1))
        queued = deque([Command()] * delay)
        history, arrived = [], None
        for tick in range(4000):
            output = follower.step(feedback[0], .025, grid)
            self.assertFalse(output.replan, output.status)
            self.assertGreaterEqual(output.speed, 0., '2D route must not become a reverse leg')
            history.append((pose, output))
            queued.append(output)
            applied = queued.popleft()
            actual = replace(applied, actual_yaw_rate=applied.actual_yaw_rate*yaw_gain)
            next_pose = integrate(pose, actual, .025)
            self.assertTrue(grid.segment_free(pose, next_pose),
                            'The delayed closed-loop trajectory left the free corridor')
            pose = next_pose
            feedback.append(pose)
            feedback.popleft()
            if output.status == 'GOAL_REACHED' and arrived is None:
                arrived = tick
            # Drain delayed commands too, rather than accepting only the first
            # reported arrival before the physical plant has stopped.
            if arrived is not None and tick-arrived > delay+12:
                break
        self.assertIsNotNone(arrived, 'Forward/spin route did not converge')
        self.assertLessEqual(math.hypot(pose[0]-route[-1][0], pose[1]-route[-1][1]),
                             cfg.goal_tolerance+.005)
        return history, pose

    @staticmethod
    def active_phases(history):
        phases = []
        for _, output in history:
            if output.phase not in ('FORWARD', 'SPIN') or output.status != 'TRACKING':
                continue
            if not phases or phases[-1] != output.phase:
                phases.append(output.phase)
        return phases

    def test_dense_collinear_cells_do_not_stop_or_spin_at_each_grid_point(self):
        route = [(i*.05, 0., 0.) for i in range(41)]
        grid = supported_grid(lambda x, y: -.2 < x < 2.4 and abs(y) < .20)
        history, _ = self.follow(route, grid, delay=2)
        self.assertEqual(self.active_phases(history), ['FORWARD'])
        self.assertTrue(all(out.speed > 0. for _, out in history if out.status == 'TRACKING'),
                        'Collinear grid samples must not introduce intermediate stops')
        translating = [output for _, output in history if output.speed > .01]
        self.assertGreater(len(translating), 100)
        self.assertTrue(all(abs(output.yaw_rate) < 1e-9 for output in translating))

    def test_one_explicit_right_angle_turn_follows_a_narrow_L_corridor(self):
        route = [(i*.05, 0., 0.) for i in range(25)]
        route += [(1.2, 0., math.pi/2)]
        route += [(1.2, i*.05, math.pi/2) for i in range(1, 41)]
        grid = supported_grid(lambda x, y:
            (-.20 < x < 1.40 and abs(y) < .20) or
            (abs(x-1.2) < .20 and -.20 < y < 2.30))
        for gain, delay in ((1., 0), (.75, 2)):
            with self.subTest(yaw_gain=gain, delay=delay):
                history, _ = self.follow(route, grid, yaw_gain=gain, delay=delay)
                self.assertEqual(self.active_phases(history), ['FORWARD', 'SPIN', 'FORWARD'])
                spins = [(pose, out) for pose, out in history if out.phase == 'SPIN']
                self.assertTrue(spins)
                self.assertTrue(all(out.speed == 0. for _, out in spins))
                self.assertTrue(all(math.hypot(p[0]-1.2, p[1]) < .05 for p, _ in spins))

    def test_goal_behind_uses_stationary_half_turn_then_forward_straight(self):
        route = [(0., 0., 0.), (0., 0., math.pi)]
        route += [(-i*.05, 0., math.pi) for i in range(1, 41)]
        grid = GridMap(61, 21, .05, -2.5, -.525,
                       [0 if abs(-.525+(y+.5)*.05) < .20 else 100
                        for y in range(21) for _ in range(61)])
        history, _ = self.follow(route, grid, delay=2)
        self.assertEqual(self.active_phases(history), ['SPIN', 'FORWARD'])
        spin_poses = [pose for pose, out in history if out.phase == 'SPIN']
        self.assertTrue(all(math.hypot(p[0], p[1]) < 1e-9 for p in spin_poses))
        self.assertLess(max(abs(pose[1]) for pose, _ in history), .06,
                        'A rear goal must not require an automotive turning arc')
        moving = [(pose, out) for pose, out in history if out.speed > .01]
        self.assertTrue(moving)
        self.assertLess(abs(wrap(moving[0][0][2]-math.pi)), .06)

    def test_explicit_corner_spin_absorbs_incoming_heading_error_without_countersteer(self):
        grid = GridMap(141, 141, .05, -3.5, -3.5, [0]*(141*141))
        for sign in (-1, 1):
            with self.subTest(turn_sign=sign):
                angle = sign*math.pi/2
                route = [(0., 0., 0.), (1.2, 0., 0.),
                         (1.2, 0., angle), (1.2, sign*2., angle)]
                # The vehicle has reached the corner already 5.7 degrees into
                # its intended turn. Turning back to the incoming leg first
                # reproduces the unnecessary small CUSP_ALIGN seen in logs.
                history, _ = self.follow(route, grid, pose=(1.2, 0., sign*.10),
                                         yaw_gain=.75, delay=2)
                self.assertFalse(any(out.phase == 'CUSP_ALIGN' for _, out in history),
                                 'An explicit spin must not first turn back to the incoming heading')
                self.assertEqual((history[0][1].speed, history[0][1].yaw_rate), (0., 0.))
                spins = [out for _, out in history if out.phase == 'SPIN']
                self.assertTrue(spins)
                self.assertTrue(all(sign*out.actual_yaw_rate >= -1e-9 for out in spins))
                self.assertGreater(sign*spins[0].actual_yaw_rate, 0.)
                self.assertLessEqual(abs(spins[0].actual_yaw_rate), .8*.025+1e-9)

    def test_explicit_spin_still_checks_collision_and_gear_cusp_still_aligns(self):
        cfg = FollowerConfig(max_speed=.35, max_yaw_rate=.6, max_yaw_acceleration=.8)
        follower = HybridFollower(cfg)
        corner_pose = (1.2, 0., .10)
        follower.set_path([(0., 0., 0.), (1.2, 0., 0.),
                           (1.2, 0., math.pi/2), (1.2, 2., math.pi/2)])
        self.assertEqual(follower.step(corner_pose, .025).phase, 'CUSP_STOP')
        blocked = GridMap(81, 81, .05, -.5, -.5, [0]*(81*81),
                          obstacle_points=[corner_pose[:2]], planning_radius=.30,
                          precise_geometry=True)
        output = follower.step(corner_pose, .025, blocked)
        self.assertEqual(output.status, 'REPLAN_PATH_BLOCKED')
        self.assertEqual((output.speed, output.yaw_rate), (0., 0.))
        follower.reset()
        follower.set_path([(0., 0., 0.), (1.2, 0., 0.), (0., 0., 0.)])
        output = follower.step(corner_pose, .025)
        self.assertEqual(output.phase, 'CUSP_ALIGN')
        self.assertLess(output.actual_yaw_rate, 0.)

    def test_wall_clearance_is_not_inflated_again_or_cut_by_tracking(self):
        wall = [(i*.05, 0.) for i in range(-10, 61)]
        # Raw wall is 36 cm below the centreline; the requested 30 cm circle
        # leaves 6 cm clearance. Supported cells use the exact obstacle circles.
        grid = GridMap(81, 51, .05, -.5, -.5, [0]*(81*51),
                       obstacle_points=wall, planning_radius=.30, precise_geometry=True)
        route = [(i*.05, .36, 0.) for i in range(41)]
        history, _ = self.follow(route, grid, pose=(0., .36, -.02), delay=2)
        self.assertEqual(self.active_phases(history), ['FORWARD'])
        self.assertGreaterEqual(min(pose[1] for pose, _ in history), .30)


if __name__ == '__main__':
    unittest.main(verbosity=2)
