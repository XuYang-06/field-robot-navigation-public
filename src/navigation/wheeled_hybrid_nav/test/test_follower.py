#!/usr/bin/env python3
"""ROS-free behavioural checks for continuous forward tracking."""
from collections import deque
from dataclasses import replace
import math
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from follower_core import FollowerConfig, GridMap, HybridFollower, wrap


def line(length=4.0, yaw=0.0):
    count = math.ceil(length / 0.05)
    return [(length*i/count*math.cos(yaw), length*i/count*math.sin(yaw), yaw)
            for i in range(count + 1)]


def integrate(pose, command, dt):
    x, y, heading = pose
    v, w = command.speed, command.actual_yaw_rate
    if abs(w) < 1e-9:
        return (x + v*dt*math.cos(heading), y + v*dt*math.sin(heading), heading)
    return (x + v/w*(math.sin(heading+w*dt)-math.sin(heading)),
            y - v/w*(math.cos(heading+w*dt)-math.cos(heading)), wrap(heading+w*dt))


class GridGeometryTests(unittest.TestCase):
    def test_short_corner_clip_is_not_skipped(self):
        data = [0] * 9
        data[1] = 100
        grid = GridMap(3, 3, 1., 0., 0., data)
        # Both endpoints are free. The old 0.45-cell sampling used just those
        # endpoints, missing the short passage through occupied cell (1, 0).
        a, b = (.9, .98), (1.2, 1.02)
        self.assertTrue(grid.free(*a))
        self.assertTrue(grid.free(*b))
        self.assertFalse(grid.segment_free(a, b))
        self.assertFalse(grid.segment_free(b, a))
        self.assertTrue(grid.segment_free((.9, 1.02), (1.2, 1.08)))

    def test_supercover_includes_exact_corners_and_grid_edges(self):
        data = [0] * 16
        data[1*4+2] = 100
        grid = GridMap(4, 4, 1., 0., 0., data)
        # At (2, 2), the segment touches the occupied lower-right cell.
        self.assertFalse(grid.segment_free((1.5, 1.5), (2.5, 2.5)))
        # An entire segment on that cell's top edge must also be checked.
        self.assertFalse(grid.segment_free((2.1, 2.), (2.9, 2.)))
        self.assertTrue(grid.segment_free((2.1, 2.00001), (2.9, 2.00001)))
        self.assertTrue(grid.segment_free((1.5, 2.5), (1.5, 2.5)))
        self.assertFalse(grid.segment_free((2.5, 1.5), (2.5, 1.5)))

    def test_subcell_point_geometry_checks_points_and_whole_segments(self):
        raster_only = GridMap(5, 5, 1., 0., 0., [0]*25)
        grid = GridMap(5, 5, 1., 0., 0., [0]*25,
                       obstacle_points=[(1.51, 1.51)], planning_radius=.04)
        a, b = (1.2, 1.51), (1.8, 1.51)
        self.assertTrue(raster_only.segment_free(a, b))
        self.assertTrue(grid.free(*a))
        self.assertTrue(grid.free(*b))
        self.assertFalse(grid.free(1.52, 1.52))
        self.assertFalse(grid.segment_free(a, b))
        self.assertFalse(grid.segment_free(b, a))
        self.assertFalse(grid.segment_free((1.2, 1.55), (1.8, 1.55)))
        self.assertTrue(grid.segment_free((1.2, 1.55001), (1.8, 1.55001)))

    def test_geometry_respects_endcaps_and_hash_boundaries(self):
        # Negative world coordinates and an obstacle in the next hash bucket.
        grid = GridMap(40, 40, .1, -2., -2., [0]*1600,
                       obstacle_points=[(-.099, -.501)], planning_radius=.1)
        self.assertFalse(grid.free(-.101, -.501))
        self.assertFalse(grid.segment_free((-.4, -.501), (-.15, -.501)))
        self.assertTrue(grid.segment_free((-.4, -.501), (-.201, -.501)))
        self.assertFalse(grid.segment_free((-.101, -.501), (-.101, -.501)))

    def test_rotated_grid_traversal_and_world_point_geometry(self):
        angle = .73
        def world(p):
            return (10. + math.cos(angle)*p[0] - math.sin(angle)*p[1],
                    -7. + math.sin(angle)*p[0] + math.cos(angle)*p[1])
        data = [0]*9
        data[1] = 100
        grid = GridMap(3, 3, 1., 10., -7., data, origin_yaw=angle,
                       obstacle_points=[world((1.5, 1.5))], planning_radius=.08)
        self.assertFalse(grid.segment_free(world((.9, .98)), world((1.2, 1.02))))
        self.assertFalse(grid.segment_free(world((1.2, 1.5)), world((1.8, 1.5))))
        self.assertTrue(grid.segment_free(world((1.2, 1.7)), world((1.8, 1.7))))
        self.assertFalse(grid.free(*world((1.52, 1.52))))

    def test_unknown_outside_and_invalid_geometry_are_not_traversable(self):
        data = [0]*9
        data[4] = -1
        blocked = GridMap(3, 3, 1., 0., 0., data)
        allowed = GridMap(3, 3, 1., 0., 0., data, allow_unknown=True)
        self.assertFalse(blocked.segment_free((.5, 1.5), (2.5, 1.5)))
        self.assertTrue(allowed.segment_free((.5, 1.5), (2.5, 1.5)))
        self.assertFalse(allowed.segment_free((.5, 1.5), (3.1, 1.5)))
        self.assertFalse(allowed.segment_free((math.nan, 1.5), (2.5, 1.5)))
        with self.assertRaises(ValueError):
            GridMap(1, 1, 1., 0., 0., [0], planning_radius=-.1)
        with self.assertRaises(ValueError):
            GridMap(1, 1, 1., 0., 0., [0], obstacle_points=[(math.inf, 0.)])

    def test_precise_geometry_separates_supported_inflation_from_real_clearance(self):
        arguments = dict(obstacle_points=[(.009, .271)], planning_radius=.26)
        legacy = GridMap(40, 40, .1, -2., -2., [100]*1600, **arguments)
        precise = GridMap(40, 40, .1, -2., -2., [100]*1600,
                          precise_geometry=True, **arguments)
        self.assertFalse(legacy.free(0., 0.))
        self.assertTrue(precise.free(0., 0.))
        self.assertTrue(precise.segment_free((0., 0.), (.5, 0.)))
        # Free endpoints never permit a segment to cross the actual obstacle circle.
        a, b = (-.5, .1), (.5, .1)
        self.assertTrue(precise.free(*a))
        self.assertTrue(precise.free(*b))
        self.assertFalse(precise.segment_free(a, b))
        self.assertFalse(precise.segment_free(b, a))
        self.assertFalse(precise.free(.009, .011))
        self.assertTrue(precise.free(.009, .01099))

    def test_precise_geometry_requires_ground_even_when_unknown_is_allowed(self):
        data = [100]*9
        data[4] = -1
        precise = GridMap(3, 3, 1., 0., 0., data, allow_unknown=True,
                          obstacle_points=[], precise_geometry=True)
        self.assertTrue(precise.free(.5, 1.5))
        self.assertFalse(precise.free(1.5, 1.5))
        self.assertFalse(precise.segment_free((.5, 1.5), (2.5, 1.5)))
        self.assertFalse(precise.segment_free((.5, .5), (3.1, .5)))
        # Closed-cell support checks still reject touching the unknown cell's corner.
        self.assertFalse(precise.segment_free((.5, 1.5), (1.5, .5)))

    def test_precise_geometry_requires_explicit_obstacles_and_valid_support_values(self):
        with self.assertRaises(ValueError):
            GridMap(1, 1, 1., 0., 0., [100], precise_geometry=True)
        grid = GridMap(5, 1, 1., 0., 0., [0, 99, 100, -1, 101],
                       allow_unknown=True, obstacle_points=[], precise_geometry=True)
        self.assertEqual([grid.free(x+.5, .5) for x in range(5)],
                         [True, True, True, False, False])


class FollowerTests(unittest.TestCase):

    def test_endpoint_miss_handles_final_goal_and_reverse_cusp(self):
        cases = (
            ([(0., 0., 0.), (1., 0., 0.)], (.99, .20, -.4)),
            ([(0., 0., 0.), (-1., 0., 0.), (-1., 0., math.pi/2),
              (-1., -1., math.pi/2)], (-.99, .06, .4)),
        )
        for route, pose in cases:
            with self.subTest(reverse=route[1][0] < 0):
                follower = HybridFollower(FollowerConfig(max_speed=.2))
                follower.set_path(route)
                output = follower.step(pose, 1./30)
                self.assertEqual(output.status, 'REPLAN_ENDPOINT_MISSED')
                self.assertTrue(output.replan)
                self.assertEqual((output.speed, output.actual_yaw_rate), (0., 0.))

    def test_endpoint_miss_includes_floating_point_braking_boundary(self):
        for tolerance in (.04, .18):
            with self.subTest(tolerance=tolerance):
                follower = HybridFollower(FollowerConfig(goal_tolerance=tolerance))
                follower.set_path([(0., 0., 0.), (1., 0., 0.)])
                pose = (1. - tolerance*.5 - 4e-15, tolerance + .02, -.5)
                output = follower.step(pose, 1./30)
                self.assertEqual(output.status, 'REPLAN_ENDPOINT_MISSED')
                self.assertEqual((output.speed, output.yaw_rate), (0., 0.))

    def test_endpoint_miss_keeps_collision_stop_and_original_cusp_acceptance(self):
        route = [(0., 0., 0.), (1., 0., 0.), (1., 0., math.pi/2),
                 (1., 1., math.pi/2)]
        follower = HybridFollower(FollowerConfig(max_speed=.2))
        follower.set_path(route)
        pose = (.99, .06, -.4)
        blocked = GridMap(80, 80, .05, -1., -1., [0]*6400,
            obstacle_points=[pose[:2]], planning_radius=.26, precise_geometry=True)
        output = follower.step(pose, 1./30, blocked)
        self.assertEqual(output.status, 'REPLAN_PATH_BLOCKED')
        self.assertEqual((output.speed, output.actual_yaw_rate), (0., 0.))
        follower.reset()
        follower.set_path(route)
        output = follower.step((.99, .02, 0.), 1./30)
        self.assertEqual(output.phase, 'CUSP_STOP')
        self.assertFalse(output.replan)

    def test_reverse_straight_uses_negative_speed_without_turning(self):
        follower = HybridFollower(FollowerConfig(max_speed=.2))
        follower.set_path([(-i*.05, 0., 0.) for i in range(41)], 1)
        pose = (0., 0., 0.)
        for _ in range(500):
            output = follower.step(pose, .05)
            self.assertFalse(output.replan, output.status)
            self.assertLessEqual(output.speed, 0.)
            self.assertAlmostEqual(output.actual_yaw_rate, 0.)
            if output.status == 'GOAL_REACHED':
                break
            self.assertEqual(output.phase, 'REVERSE')
            self.assertEqual(output.direction, -1)
            self.assertGreater(output.selected_lookahead, 0.)
            pose = integrate(pose, output, .05)
        self.assertEqual(output.status, 'GOAL_REACHED')
        self.assertLess(abs(pose[0]+2.), .18)

    def test_reverse_curve_preserves_body_yaw_and_turn_sign(self):
        radius = .8
        route = [(-radius*math.sin(t), radius*(1-math.cos(t)), -t)
                 for t in [i*math.pi/2/80 for i in range(81)]]
        follower = HybridFollower(FollowerConfig(max_speed=.2))
        follower.set_path(route)
        pose = (0., 0., 0.)
        for _ in range(500):
            output = follower.step(pose, .025)
            self.assertFalse(output.replan, output.status)
            self.assertLessEqual(output.speed, 0.)
            if output.status == 'GOAL_REACHED':
                break
            self.assertLess(output.actual_yaw_rate, 0.)
            pose = integrate(pose, output, .025)
        self.assertEqual(output.status, 'GOAL_REACHED')
        self.assertLess(math.hypot(pose[0]+radius, pose[1]-radius), .18)
        self.assertLess(pose[2], -1.)

    def test_forward_reverse_cusp_brakes_and_emits_zero_before_switch(self):
        config = FollowerConfig(max_speed=.2, max_yaw_rate=.3,
                                max_acceleration=.25, max_yaw_acceleration=.5)
        follower = HybridFollower(config)
        route = [(i*.05, 0., 0.) for i in range(21)]
        route += [(1.-i*.05, 0., 0.) for i in range(1,31)]
        follower.set_path(route)
        pose = (0., 0., 0.)
        history = []
        for _ in range(1200):
            output = follower.step(pose, 1./30)
            self.assertFalse(output.replan, output.status)
            history.append((output.speed, output.phase, pose))
            if output.status == 'GOAL_REACHED':
                break
            pose = integrate(pose, output, 1./30)
        self.assertEqual(output.status, 'GOAL_REACHED')
        reverse = next(i for i, row in enumerate(history) if row[0] < 0.)
        self.assertEqual(history[reverse-1][0], 0.)
        self.assertEqual(history[reverse-1][1], 'CUSP_STOP')
        self.assertLessEqual(abs(history[reverse-1][2][0]-1.), .04+.001)
        for a, b in zip(history[:reverse], history[1:reverse]):
            self.assertLessEqual(a[0]-b[0], config.max_deceleration/30+1e-7)
        self.assertLess(abs(pose[0]+.5), .18)

    def test_at_cusp_residual_yaw_brakes_without_target_behind_replan(self):
        follower = HybridFollower(FollowerConfig(max_speed=.2,max_yaw_rate=.3,
                                                 max_yaw_acceleration=.5))
        follower.set_path([(0.,0.,0.),(1.,0.,0.),(0.,0.,0.)])
        follower.step((0.,0.,0.),.025)
        child = follower._phase_follower
        child.progress, child.last_pose = .9999, (.9999,0.,0.)
        child.speed, child.yaw_rate = 0., .15
        follower.speed, follower.yaw_rate = 0., .15
        pose = (.9999,0.,0.)
        for _ in range(30):
            output = follower.step(pose,.025)
            self.assertFalse(output.replan,output.status)
            pose = integrate(pose,output,.025)
            if output.phase == 'CUSP_STOP':break
        self.assertEqual(output.phase,'CUSP_STOP')
        self.assertEqual(output.actual_yaw_rate,0.)

    def test_spin_samples_merge_and_heartbeat_does_not_restart_turn(self):
        follower = HybridFollower(FollowerConfig(max_speed=.2, max_yaw_rate=.3,
                                                 max_yaw_acceleration=.5))
        start_yaw = 3.05
        route = [(0., 0., wrap(start_yaw+i*math.pi/2/18)) for i in range(19)]
        follower.set_path(route, 1)
        pose = (0., 0., start_yaw)
        zeros_before_arrival = 0
        for i in range(500):
            if i in (25, 80, 120):
                follower.set_path(route, 1 if i < 100 else 2)
            output = follower.step(pose, .025)
            self.assertFalse(output.replan, output.status)
            self.assertEqual(output.speed, 0.)
            if output.status == 'GOAL_REACHED':
                break
            self.assertEqual(output.phase, 'SPIN')
            self.assertGreaterEqual(output.actual_yaw_rate, 0.)
            zeros_before_arrival += int(output.actual_yaw_rate == 0.)
            pose = integrate(pose, output, .025)
        self.assertEqual(output.status, 'GOAL_REACHED')
        self.assertEqual(zeros_before_arrival, 0)
        self.assertLess(abs(wrap(pose[2]-route[-1][2])), .04)

    def test_spin_then_drive_keeps_robot_stationary_until_yaw_is_ready(self):
        follower = HybridFollower(FollowerConfig(max_speed=.2, max_yaw_rate=.3))
        route = [(0., 0., i*math.pi/2/18) for i in range(19)]
        route += [(0., i*.05, math.pi/2) for i in range(1,31)]
        follower.set_path(route)
        pose = (0., 0., 0.)
        saw_spin = False
        for _ in range(1000):
            output = follower.step(pose, .025)
            self.assertFalse(output.replan, output.status)
            if output.phase == 'SPIN':
                saw_spin = True
                self.assertEqual(pose[:2], (0., 0.))
            if output.speed > 0.:
                self.assertLess(abs(wrap(pose[2]-math.pi/2)), .05)
            if output.status == 'GOAL_REACHED':
                break
            pose = integrate(pose, output, .025)
        self.assertTrue(saw_spin)
        self.assertEqual(output.status, 'GOAL_REACHED')
        self.assertLess(math.hypot(pose[0],pose[1]-1.5), .18)

    def test_spin_brakes_with_measured_gain_and_command_feedback_delays(self):
        # Plant gain fitted from the physical trial, 200 ms command delay and
        # 100 ms pose feedback delay. This is a bounded ideal-plant regression,
        # not a claim that hardware dynamics are fully identified.
        for turn in (math.pi/2, -math.pi/2, 3*math.pi/2):
            follower = HybridFollower(FollowerConfig(max_speed=.2,max_yaw_rate=.3,
                max_acceleration=.25,max_yaw_acceleration=.5))
            follower.set_path([(0.,0.,wrap(i*turn/72)) for i in range(73)])
            pose = (0.,0.,0.)
            poses, commands = [pose]*4, [(0.,0.)]*6
            arrived = None
            for i in range(1000):
                output = follower.step(poses[0],1./30)
                self.assertFalse(output.replan)
                self.assertEqual(output.speed,0.)
                commands.append((output.speed,output.yaw_rate))
                v,w = commands.pop(0)
                w *= 2.879 if w >= 0. else 2.380
                pose = follower._advance(pose,v,w,1./30)
                poses.append(pose)
                poses.pop(0)
                if output.status == 'GOAL_REACHED' and arrived is None:
                    arrived = i
                if arrived is not None and i-arrived > 30:
                    break
            self.assertIsNotNone(arrived)
            self.assertLess(abs(wrap(pose[2]-turn)),.04)

    def test_spin_compensation_finishes_with_deadband_and_delayed_low_gain(self):
        # Measured -0.10 ROS for 1 s turned 5.392 degrees on 2026-10-24.
        # Include response down to .3 of the old fitted gain, without widening
        # the original .04 rad heading tolerance or changing moving steering.
        for kind in ('cusp', 'spin', 'spin_then_drive'):
            for gain_scale in (.3, .4, .6, 1.0):
                for angle in (-math.radians(2.5), math.radians(2.5),
                              -math.radians(4.8), math.radians(4.8),
                              -math.pi/2, math.pi/2):
                    with self.subTest(kind=kind, gain=gain_scale, angle=angle):
                        cfg = FollowerConfig(max_speed=.2, max_yaw_rate=.3,
                            max_acceleration=.25, max_yaw_acceleration=.5,
                            lookahead=.25, min_spin_command_yaw_rate=.10)
                        follower = HybridFollower(cfg)
                        target = 0. if kind == 'cusp' else angle
                        pose = (-.21, 0., angle) if kind == 'cusp' else (0., 0., 0.)
                        route = ([(0.,0.,0.),(-.21,0.,0.),(.79,0.,0.)]
                                 if kind == 'cusp' else [(0.,0.,0.),(0.,0.,angle)])
                        if kind == 'spin_then_drive':
                            route.append((math.cos(angle), math.sin(angle), angle))
                        follower.set_path(route)
                        poses, commands = [pose]*4, [(0.,0.)]*6
                        previous = None
                        zero_run = 0.
                        finished_at = None
                        turn_signs = []
                        for tick in range(1800):
                            output = follower.step(poses[0], 1./30)
                            self.assertFalse(output.replan, output.status)
                            if output.phase in ('CUSP_ALIGN', 'SPIN', 'CUSP_STOP'):
                                self.assertEqual(output.speed, 0.)
                            if previous is not None and output.phase in ('SPIN', 'CUSP_ALIGN'):
                                self.assertLessEqual(abs(output.actual_yaw_rate-previous.actual_yaw_rate),
                                                     cfg.max_yaw_acceleration/30+1e-9)
                            if abs(output.yaw_rate) > .005:
                                sign = 1 if output.yaw_rate > 0 else -1
                                if not turn_signs or turn_signs[-1] != sign:
                                    turn_signs.append(sign)
                            if output.phase == 'CUSP_STOP' or output.status == 'GOAL_REACHED':
                                self.assertGreaterEqual(zero_run, cfg.spin_settle_time-1./30)
                                self.assertLessEqual(abs(wrap(pose[2]-target)), .04)
                            zero_run = zero_run+1./30 if abs(output.yaw_rate)<1e-9 else 0.
                            if output.speed > 0.:
                                self.assertEqual(previous.phase, 'CUSP_STOP')
                                self.assertEqual(previous.speed, 0.)
                                self.assertEqual(previous.yaw_rate, 0.)
                                self.assertLessEqual(abs(wrap(pose[2]-target)), .04)
                                break
                            commands.append((output.speed, output.yaw_rate))
                            speed, yaw = commands.pop(0)
                            yaw = (0. if abs(yaw)<.06 else yaw * gain_scale *
                                   (cfg.yaw_ratio_left if yaw>=0. else cfg.yaw_ratio_right))
                            pose = follower._advance(pose, speed, yaw, 1./30)
                            poses.append(pose)
                            poses.pop(0)
                            previous = output
                            if output.status == 'GOAL_REACHED':
                                finished_at = tick if finished_at is None else finished_at
                                if tick-finished_at > 30:
                                    self.assertLessEqual(abs(wrap(pose[2]-target)), .04)
                                    break
                        self.assertLess(tick,1799,'stationary turn did not finish')
                        self.assertLessEqual(len(turn_signs)-1,1,'repeated yaw oscillation')

    def test_spin_compensation_disabled_preserves_deadband_baseline(self):
        follower = HybridFollower(FollowerConfig(max_speed=.2,max_yaw_rate=.3,
                                                max_yaw_acceleration=.5))
        follower.set_path([(0.,0.,0.),(0.,0.,math.radians(4.8))])
        for _ in range(1350):
            output = follower.step((0.,0.,0.),1./30)
            self.assertEqual(output.phase,'SPIN')
            self.assertLess(abs(output.yaw_rate),.06)
        self.assertEqual(follower.config.min_spin_command_yaw_rate,0.)

    def test_stalled_small_turn_retries_through_20hz_sampling_and_stiction(self):
        # The 62.5 s field stall had a 6.88 degree residual, ~.10 ROS deadband,
        # and a 30 Hz follower feeding two 20 Hz stages. A one-frame peak cannot
        # break static friction; these plant assumptions are not calibration.
        for kind in ('spin', 'cusp'):
            for sign in (-1, 1):
                for gate_phase, bridge_phase in ((0, 0), (10, 20), (20, 10)):
                    with self.subTest(kind=kind, sign=sign, phases=(gate_phase, bridge_phase)):
                        cfg = FollowerConfig(max_speed=.2, max_yaw_rate=.3,
                            max_acceleration=.25, max_yaw_acceleration=.5,
                            min_spin_command_yaw_rate=.10)
                        follower = HybridFollower(cfg)
                        angle = sign*math.radians(6.88)
                        pose = (0., 0., 0.) if kind == 'spin' else (-.21, 0., angle)
                        target = angle if kind == 'spin' else 0.
                        route = ([pose, (0., 0., target)] if kind == 'spin' else
                                 [(0., 0., 0.), (-.21, 0., 0.), (.79, 0., 0.)])
                        follower.set_path(route, 1)
                        # 1/600 s resolves both timer periods and their phase.
                        poses, commands = deque([pose]*61), deque([0.]*121)
                        raw = checked = serial = dwell = longest_dwell = 0.
                        completed = False
                        for tick in range(600*25):
                            if tick % 20 == 0:
                                output = follower.step(poses[0], 1./30)
                                self.assertFalse(output.replan)
                                raw = output.yaw_rate
                                if output.phase == 'CUSP_STOP' or output.status == 'GOAL_REACHED':
                                    completed = True
                                    break
                            if tick % 30 == gate_phase:
                                checked = raw
                            if tick % 30 == bridge_phase:
                                serial = checked
                            commands.append(serial)
                            applied = commands.popleft()
                            dwell = dwell+1./600 if abs(applied) >= .10-1e-9 else 0.
                            longest_dwell = max(longest_dwell, dwell)
                            # Require 120 ms above deadband before the wheels move,
                            # then use .4 of the old measured directional gain.
                            rate = (applied*(2.879 if applied >= 0. else 2.380)*.4
                                    if dwell >= .12 else 0.)
                            pose = (pose[0], pose[1], wrap(pose[2]+rate/600))
                            poses.append(pose)
                            poses.popleft()
                        self.assertTrue(completed, 'minimum pulse never overcame stiction')
                        self.assertGreaterEqual(longest_dwell+1e-9, cfg.min_spin_hold_time)
                        self.assertLessEqual(abs(wrap(target-pose[2])), cfg.spin_tolerance)

    def test_retry_hold_yields_to_arrival_overshoot_collision_and_cancel(self):
        for operation in ('arrival', 'overshoot', 'collision', 'stop', 'reset',
                          'new_path', 'empty_path'):
            with self.subTest(operation=operation):
                cfg = FollowerConfig(max_speed=.2, max_yaw_rate=.3,
                    max_yaw_acceleration=.5, min_spin_command_yaw_rate=.10)
                follower = HybridFollower(cfg)
                follower.set_path([(0., 0., 0.), (0., 0., .12)], 1)
                for _ in range(100):
                    previous = follower.step((0., 0., 0.), 1./30)
                    if follower._spin_hold_required and follower._spin_minimum_elapsed > 0.:
                        break
                self.assertTrue(follower._spin_hold_required)
                self.assertTrue(0. < follower._spin_minimum_elapsed < cfg.min_spin_hold_time)
                held = follower._spin_minimum_elapsed
                follower.set_path([(0., 0., 0.), (0., 0., .12)], 1)
                self.assertEqual(follower._spin_minimum_elapsed, held)
                if operation in ('arrival', 'overshoot'):
                    pose = (0., 0., .10 if operation == 'arrival' else .20)
                    output = follower.step(pose, 1./30)
                    self.assertTrue(follower._spin_braking)
                    self.assertLess(output.yaw_rate, previous.yaw_rate)
                    self.assertAlmostEqual(previous.actual_yaw_rate-output.actual_yaw_rate,
                                           cfg.max_yaw_acceleration/30)
                    continue
                if operation == 'collision':
                    grid = GridMap(5, 5, .1, -.25, -.25, [100]*25)
                    output = follower.step((0., 0., 0.), 1./30, grid)
                    self.assertTrue(output.replan)
                    self.assertEqual((output.speed, output.yaw_rate), (0., 0.))
                elif operation == 'stop':
                    output = follower.stop()
                    self.assertEqual((output.speed, output.yaw_rate), (0., 0.))
                elif operation == 'reset':
                    follower.reset()
                elif operation == 'empty_path':
                    follower.set_path([], 2)
                else:
                    follower.set_path([(0., 0., 0.), (1., 0., 0.)], 2)
                    follower.step((0., 0., 0.), 1./30)
                self.assertFalse(follower._spin_hold_required)
                self.assertFalse(follower._spin_braking)
                self.assertEqual(follower._spin_minimum_elapsed, 0.)
                self.assertEqual(follower._spin_observed_rotation, 0.)


    def test_stronger_spin_has_its_own_limit_and_keeps_collision_stop(self):
        for sign in (-1., 1.):
            cfg = FollowerConfig(max_yaw_rate=.3, max_yaw_acceleration=.5,
                min_spin_command_yaw_rate=.15, max_spin_yaw_rate=.45)
            follower = HybridFollower(cfg)
            follower.set_path([(0.,0.,0.), (0.,0.,sign*math.radians(4.8))])
            peak = 0.
            for _ in range(300):
                command = follower.step((0.,0.,0.), 1./30)
                peak = max(peak, abs(command.yaw_rate))
                self.assertEqual(command.speed, 0.)
                self.assertLessEqual(abs(command.actual_yaw_rate), .45+1e-9)
            self.assertGreaterEqual(peak, .15-1e-9)
            blocked = GridMap(5,5,.1,-.25,-.25,[100]*25)
            command = follower.step((0.,0.,0.), 1./30, blocked)
            self.assertEqual((command.speed,command.yaw_rate),(0.,0.))
            self.assertTrue(command.replan)
        for value in (-.1, math.nan, math.inf):
            with self.subTest(limit=value), self.assertRaises(ValueError):
                FollowerConfig(max_spin_yaw_rate=value)
        with self.assertRaises(ValueError):
            FollowerConfig(min_spin_command_yaw_rate=.17,max_spin_yaw_rate=.45)

    def test_spin_compensation_clears_on_stop_reset_and_new_path(self):
        for operation in ('stop','reset','new_path','empty_path'):
            with self.subTest(operation=operation):
                follower = HybridFollower(FollowerConfig(max_speed=.2,max_yaw_rate=.3,
                    max_yaw_acceleration=.5,min_spin_command_yaw_rate=.10))
                route = [(0.,0.,0.),(0.,0.,.084)]
                follower.set_path(route,1)
                for _ in range(30):
                    follower.step((0.,0.,0.),1./30)
                    if follower._spin_braking:
                        break
                self.assertTrue(follower._spin_braking)
                # Repeated path heartbeats must not restart the pulse.
                follower.set_path(route,1)
                self.assertTrue(follower._spin_braking)
                if operation == 'stop':
                    command = follower.stop()
                    self.assertEqual((command.speed,command.yaw_rate),(0.,0.))
                elif operation == 'reset':
                    follower.reset()
                elif operation == 'empty_path':
                    follower.set_path([],2)
                else:
                    follower.set_path([(0.,0.,0.),(0.,0.,-.2)],2)
                self.assertFalse(follower._spin_braking)
                self.assertEqual(follower._spin_settle_elapsed,0.)

    def test_spin_compensation_preserves_collision_stop_and_validates_limits(self):
        follower = HybridFollower(FollowerConfig(max_speed=.2,max_yaw_rate=.3,
            max_yaw_acceleration=.5,min_spin_command_yaw_rate=.10))
        follower.set_path([(0.,0.,0.),(0.,0.,.084)])
        for _ in range(20):
            follower.step((0.,0.,0.),1./30)
        grid = GridMap(5,5,.1,-.25,-.25,[100]*25)
        command = follower.step((0.,0.,0.),1./30,grid)
        self.assertTrue(command.replan)
        self.assertEqual((command.speed,command.yaw_rate),(0.,0.))
        self.assertFalse(follower._spin_braking)
        for value in (-.1,math.nan,math.inf,.11):
            with self.subTest(invalid=value), self.assertRaises(ValueError):
                FollowerConfig(max_yaw_rate=.3,min_spin_command_yaw_rate=value)
        for value in (0., -.1, math.nan, math.inf):
            with self.subTest(invalid_hold=value), self.assertRaises(ValueError):
                FollowerConfig(min_spin_hold_time=value)

    def test_short_reverse_cusp_is_executed_and_matches_body_yaw(self):
        # The 31.9 mm primitive used to fit completely inside the 40 mm cusp
        # tolerance, so neither its translation nor its planned yaw happened.
        for distance, rotation in ((.03192, -.0532), (.1045865, .1745329)):
            cfg = FollowerConfig(max_speed=.2, max_yaw_rate=.3,
                                 max_acceleration=.25, max_yaw_acceleration=.5,
                                 lookahead=.25, minimum_lookahead=.18)
            follower = HybridFollower(cfg)
            end = follower._advance((0., 0., 0.), -distance, rotation, 1.)
            final = (end[0] + math.cos(end[2]), end[1] + math.sin(end[2]), end[2])
            follower.set_path([(0.,0.,0.), end, final])
            pose = (0.,0.,0.)
            reverse_distance = 0.
            completed = False
            for _ in range(1000):
                output = follower.step(pose, 1./30)
                self.assertFalse(output.replan, (output.status, pose, distance))
                if output.speed < 0.:
                    reverse_distance -= output.speed/30
                if output.phase == 'CUSP_STOP':
                    completed = True
                    self.assertLessEqual(math.dist(pose[:2], end[:2]), cfg.cusp_tolerance)
                    self.assertLessEqual(abs(wrap(pose[2]-end[2])), cfg.spin_tolerance)
                    break
                pose = integrate(pose, output, 1./30)
            self.assertTrue(completed)
            self.assertGreater(reverse_distance, distance*.59)



    def test_cusp_alignment_keeps_point_circle_collision_check(self):
        follower = HybridFollower(FollowerConfig(max_speed=.2))
        follower.set_path([(0.,0.,0.),(-.03,0.,.2),(.5,.1,.2)])
        # Simulate the translation reaching its cusp with residual heading.
        follower._cusp_alignment = True
        grid = GridMap(100,100,.05,-2.,-2.,[0]*10000,
                       obstacle_points=[(-.03,.29)],planning_radius=.3)
        output = follower.step((-.03,0.,0.), 1./30, grid)
        self.assertEqual(output.status, 'REPLAN_PATH_BLOCKED')
        self.assertEqual((output.speed, output.actual_yaw_rate), (0.,0.))

    def test_reverse_and_spin_keep_raw_obstacle_checks(self):
        cfg = FollowerConfig(max_speed=.2)
        follower = HybridFollower(cfg)
        follower.set_path([(0.,0.,0.),(-1.,0.,0.)])
        grid = GridMap(100,100,.05,-2.,-2.,[0]*10000,
                       obstacle_points=[(-.2,0.)],planning_radius=.05)
        self.assertEqual(follower.step((0.,0.,0.),.05,grid).status,'REPLAN_PATH_BLOCKED')
        follower.set_path([(0.,0.,0.),(0.,0.,math.pi/2)])
        grid = GridMap(100,100,.05,-2.,-2.,[0]*10000,
                       obstacle_points=[(.29,0.)],planning_radius=.3)
        self.assertEqual(follower.step((0.,0.,0.),.05,grid).status,'REPLAN_PATH_BLOCKED')

    def test_precise_geometry_forward_exits_inflated_cells_outside_real_circle(self):
        # The demonstration started about 27 cm beside the old point; the
        # nominal 26 cm circle permits moving away despite a lethal raster cell.
        grid = GridMap(60, 60, .1, -2., -2., [100]*3600,
                       obstacle_points=[(.009, .271)], planning_radius=.26,
                       precise_geometry=True)
        follower = HybridFollower(FollowerConfig(max_speed=.2))
        follower.set_path(line(1.))
        pose = (0., 0., 0.)
        for _ in range(300):
            output = follower.step(pose, .05, grid)
            self.assertFalse(output.replan, output.status)
            if output.status == 'GOAL_REACHED':
                break
            self.assertGreater(output.speed, 0.)
            pose = integrate(pose, output, .05)
        self.assertEqual(output.status, 'GOAL_REACHED')

    def test_precise_geometry_still_blocks_real_circle_during_reverse_and_spin(self):
        for route, obstacle in (([(0.,0.,0.),(-1.,0.,0.)],(-.5,0.)),
                                ([(0.,0.,0.),(0.,0.,math.pi/2)],(0.,.25))):
            with self.subTest(route=route):
                grid = GridMap(60,60,.1,-2.,-2.,[100]*3600,
                               obstacle_points=[obstacle],planning_radius=.26,
                               precise_geometry=True)
                follower = HybridFollower(FollowerConfig(max_speed=.2))
                follower.set_path(route)
                output = follower.step((0.,0.,0.),.05,grid)
                self.assertEqual(output.status,'REPLAN_PATH_BLOCKED')
                self.assertEqual((output.speed,output.yaw_rate),(0.,0.))
    def test_replan_from_reverse_to_forward_brakes_before_accelerating(self):
        follower = HybridFollower(FollowerConfig(max_speed=.2))
        follower.set_path([(0.,0.,0.),(-2.,0.,0.)])
        pose = (0.,0.,0.)
        for _ in range(30):
            output = follower.step(pose,.025)
            pose = integrate(pose,output,.025)
        self.assertLess(output.speed, -.1)
        follower.set_path([(pose[0],0.,0.),(pose[0]+2.,0.,0.)])
        velocities = []
        for _ in range(100):
            output = follower.step(pose,.025)
            self.assertFalse(output.replan,output.status)
            velocities.append(output.speed)
            pose = integrate(pose,output,.025)
            if output.speed > 0.:break
        positive = next(i for i,v in enumerate(velocities) if v > 0.)
        self.assertGreater(positive,0)
        self.assertEqual(velocities[positive-1],0.)

    def test_reverse_resume_after_input_stop_accelerates_from_zero(self):
        follower = HybridFollower(FollowerConfig(max_speed=.2,max_acceleration=.25))
        follower.set_path([(0.,0.,0.),(-2.,0.,0.)])
        pose = (0.,0.,0.)
        for _ in range(40):
            output = follower.step(pose,.025)
            pose = integrate(pose,output,.025)
        self.assertLess(output.speed,-.1)
        follower.stop('WAIT_ODOMETRY')
        output = follower.step(pose,.025)
        self.assertGreaterEqual(output.speed,-.25*.025-1e-9)

    def test_raw_point_clearance_stops_follower_on_free_raster(self):
        grid = GridMap(100, 100, .05, -1., -1., [0]*10000,
                       obstacle_points=[(.21, .015)], planning_radius=.025)
        follower = HybridFollower()
        follower.set_path(line())
        command = follower.step((0., 0., 0.), .1, grid)
        self.assertEqual(command.status, 'REPLAN_PATH_BLOCKED')
        self.assertEqual(command.speed, 0.)


    def test_rollout_checks_immediate_command_before_future_steering(self):
        data = [0] * (400*300)
        # The requested curve is below the vehicle, but its existing positive
        # yaw velocity cannot reverse in one tick. The immediate swept motion
        # meets this newly appearing obstacle before any future correction.
        for ix in range(101, 105):
            for iy in range(119, 124):
                data[iy*400+ix] = 100
        grid = GridMap(400, 300, .01, -1., -1., data)
        follower = HybridFollower()
        follower.set_path(line())
        follower.speed, follower.yaw_rate = .8, 1.
        output = follower.step((0., .2, 0.), 1./30, grid)
        self.assertTrue(output.replan)
        self.assertEqual((output.speed, output.actual_yaw_rate), (0., 0.))

    def test_straight_reaches_and_stays_done(self):
        follower = HybridFollower()
        route = line(3.0)
        follower.set_path(route, 1)
        pose, dt = (0.0, 0.0, 0.0), 0.05
        for _ in range(400):
            output = follower.step(pose, dt)
            self.assertFalse(output.replan)
            self.assertAlmostEqual(output.actual_yaw_rate, 0.0)
            pose = integrate(pose, output, dt)
        self.assertEqual(output.status, 'GOAL_REACHED')
        self.assertLessEqual(abs(pose[0] - 3.0), follower.config.goal_tolerance)
        follower.set_path(route, 1)
        self.assertEqual(follower.step(pose, dt).speed, 0.0)

    def test_arc_is_continuous_forward_without_spinning(self):
        radius = 0.8
        route = [(radius*math.sin(t), radius*(1-math.cos(t)), t)
                 for t in [i*math.pi/2/80 for i in range(81)]]
        follower = HybridFollower()
        follower.set_path(route)
        pose = (0.0, 0.0, 0.0)
        moving = 0
        for _ in range(400):
            output = follower.step(pose, 0.025)
            self.assertFalse(output.replan, output.status)
            self.assertFalse(output.speed == 0.0 and abs(output.actual_yaw_rate) > 0.0)
            self.assertLessEqual(abs(output.actual_yaw_rate), follower.config.max_yaw_rate)
            moving += int(output.speed > 0.0)
            pose = integrate(pose, output, 0.025)
        self.assertGreater(moving, 30)
        self.assertEqual(output.status, 'GOAL_REACHED')
        self.assertLessEqual(math.hypot(pose[0]-radius, pose[1]-radius), follower.config.goal_tolerance)

    def test_pi_wrap_tracks_forward(self):
        follower = HybridFollower()
        follower.set_path(line(3.0, math.pi-0.01))
        output = follower.step((0.0, 0.0, -math.pi+0.01), 0.05)
        self.assertEqual(output.status, 'TRACKING')
        self.assertGreater(output.speed, 0.0)
        self.assertLess(abs(output.actual_yaw_rate), 0.02)

    def test_duplicate_route_does_not_reset_progress(self):
        follower = HybridFollower()
        route = line()
        follower.set_path(route, 1)
        for x in (0.0, 0.2, 0.4, 0.6):
            follower.step((x, 0.0, 0.0), 0.1)
        previous = follower.progress
        follower.set_path(route, 2)
        self.assertEqual(follower.progress, previous)
        follower.step((0.55, 0.0, 0.0), 0.1)
        self.assertGreaterEqual(follower.progress, previous)

    def test_new_route_can_match_prefix_travelled_during_planning(self):
        follower = HybridFollower()
        follower.set_path(line(), 1)
        output = follower.step((0.85, 0., 0.), .05)
        self.assertFalse(output.replan)
        self.assertAlmostEqual(output.progress, .85)

    def test_empty_and_new_task_reset(self):
        follower = HybridFollower()
        follower.set_path(line())
        follower.step((0.0, 0.0, 0.0), 0.1)
        follower.set_path([])
        self.assertEqual(follower.step((0.0, 0.0, 0.0), 0.1).speed, 0.0)
        follower.set_path(line(2.0, math.pi/2), 4)
        output = follower.step((0.0, 0.0, math.pi/2), 0.1)
        self.assertGreater(output.speed, 0.0)
        self.assertAlmostEqual(output.actual_yaw_rate, 0.0)

    def test_blocked_inflated_grid_requests_replan(self):
        data = [0] * 10000
        # Origin (-1,-1), resolution .05; block x=.2 at the route centre.
        data[20*100+24] = 100
        grid = GridMap(100, 100, .05, -1., -1., data)
        follower = HybridFollower()
        follower.set_path(line())
        output = follower.step((0., 0., 0.), .1, grid)
        self.assertTrue(output.replan)
        self.assertEqual(output.speed, 0.)
        self.assertEqual(output.actual_yaw_rate, 0.)

    def test_no_second_footprint_inflation(self):
        data = [0] * 10000
        # Already inflated boundary 20 cm beside an otherwise free centreline.
        for x in range(20, 80):
            data[24*100+x] = 100
        grid = GridMap(100, 100, .05, -1., -1., data)
        follower = HybridFollower()
        follower.set_path(line(2.))
        output = follower.step((0., 0., 0.), .1, grid)
        self.assertFalse(output.replan)
        self.assertGreater(output.speed, 0.)

    def test_fresh_same_geometry_can_resume_after_obstacle_clears(self):
        data = [0] * 10000
        data[20*100+24] = 100
        follower = HybridFollower()
        route = line()
        follower.set_path(route, 1)
        blocked = GridMap(100, 100, .05, -1., -1., data)
        self.assertTrue(follower.step((0., 0., 0.), .1, blocked).replan)
        follower.set_path(route, 1)
        self.assertTrue(follower.step((0., 0., 0.), .1).replan)
        follower.set_path(route, 2)
        clear = GridMap(100, 100, .05, -1., -1., [0]*10000)
        self.assertGreater(follower.step((0., 0., 0.), .1, clear).speed, 0.)

    def test_deviation_replans_without_pure_spin(self):
        follower = HybridFollower()
        follower.set_path(line())
        output = follower.step((0.0, 0.8, 0.0), .1)
        self.assertTrue(output.replan)
        self.assertEqual((output.speed, output.actual_yaw_rate), (0., 0.))
        follower.set_path([(0.0, .8, 0.), (1., .8, 0.), (2., .8, 0.)])
        self.assertGreater(follower.step((0., .8, 0.), .1).speed, 0.)

    def test_heading_mismatch_requests_a_new_forward_route(self):
        follower = HybridFollower()
        follower.set_path(line())
        output = follower.step((0., 0., math.pi), .1)
        self.assertTrue(output.replan)
        self.assertEqual((output.speed, output.actual_yaw_rate), (0., 0.))

    def test_compensation_and_acceleration(self):
        config = FollowerConfig(max_acceleration=.25, max_yaw_acceleration=.5)
        follower = HybridFollower(config)
        follower.set_path([(0., 0., 0.), (.4, .1, .3), (.8, .4, .6), (1., .8, 1.)])
        output = follower.step((0., 0., 0.), .1)
        self.assertLessEqual(output.speed, .0250001)
        self.assertAlmostEqual(output.yaw_rate*config.yaw_ratio_left, output.actual_yaw_rate)

    def test_hairpin_does_not_jump_to_later_parallel_leg(self):
        follower = HybridFollower()
        follower.set_path([(0., 0., 0.), (1., 0., 0.), (1., .15, math.pi), (0., .15, math.pi)])
        follower.step((.05, .12, 0.), .1)
        self.assertLess(follower.progress, .15)

    def test_invalid_path_clears_command(self):
        follower = HybridFollower()
        follower.set_path(line())
        self.assertFalse(follower.set_path([(0., 0., 0.), (float('nan'), 1., 0.)]))
        self.assertEqual(follower.step((0., 0., 0.), .1).speed, 0.)

    def test_unknown_and_rotated_map(self):
        grid = GridMap(2, 2, 1., 0., 0., [0, 100, -1, 0], origin_yaw=math.pi/2)
        self.assertTrue(grid.free(-.5, .5))
        self.assertFalse(grid.free(-.5, 1.5))
        self.assertFalse(grid.free(-1.5, .5))


if __name__ == '__main__':
    unittest.main()
