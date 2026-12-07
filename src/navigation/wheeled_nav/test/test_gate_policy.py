#!/usr/bin/env python3
"""Pure wheelbase policy regressions; no ROS, USB, or motor dependencies."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wheeled_nav.gate_policy import GatePolicy


class GatePolicyTests(unittest.TestCase):
    def healthy(self, dry=True, expected_final_subscribers=1,
                max_speed=.1, max_yaw_rate=.1, check_bridge_capacity=False):
        policy = GatePolicy(max_speed=max_speed, max_yaw_rate=max_yaw_rate,
                            bridge_dry_run=dry,
                            expected_final_subscribers=expected_final_subscribers,
                            check_bridge_capacity=check_bridge_capacity)
        for kind in ('ready', 'raw', 'terrain', 'odom'):
            policy.observe(kind, 10.0, True, 100.0, 100.0)
        policy.bridge(dict(self.synthetic_bridge_status(), dry_run=dry, connected=not dry), 10.0)
        self.assertTrue(policy.accept_command(100.0, 'vehicle', (.07, 0, 0, 0, 0, .08),
                                              10.0, 100.0))
        return policy

    @staticmethod
    def synthetic_bridge_status():
        # Software fixture only, not a measured physical calibration.
        return {'dry_run': True, 'connected': False, 'cmd_vel_topic': '/wheeled_nav/cmd_vel',
                'state': 'ACTIVE', 'max_linear_x': 3., 'max_angular_z': 2.,
                'raw_drive_max': .5, 'raw_turn_max': .5, 'forward_gain': 1.,
                'backward_gain': 1., 'left_gain': 1., 'right_gain': 1.,
                'raw_drive_limit': .8, 'raw_turn_limit': .5}

    def test_competition_target_passes_without_clamping_with_capable_bridge(self):
        p = self.healthy(max_speed=1.4, max_yaw_rate=1., check_bridge_capacity=True)
        self.assertTrue(p.accept_command(100.01, 'vehicle', (1.4, 0, 0, 0, 0, 1.),
                                         10.01, 100.01))
        self.assertEqual(self.evaluate(p), ('READY', (1.4, 1.)))
        self.assertFalse(p.accept_command(100.02, 'vehicle', (1.401, 0, 0, 0, 0, 0),
                                          10.02, 100.02))
        self.assert_stopped(p)

    def test_output_refuses_legacy_or_saturating_bridge_mapping(self):
        for changes in ({'max_linear_x': .2}, {'max_angular_z': .35},
                        {'forward_gain': 100.}, {'left_gain': 100.},
                        {'raw_drive_limit': math.nan}, {'raw_turn_max': 0.}):
            with self.subTest(changes=changes):
                p = self.healthy(max_speed=1.4, max_yaw_rate=1., check_bridge_capacity=True)
                p.bridge(dict(self.synthetic_bridge_status(), **changes), 10.01)
                self.assertEqual(self.assert_stopped(p), 'STOP_BRIDGE_STALE_OR_INVALID')

    @staticmethod
    def counts(**updates):
        result = {'command_publishers': 1, 'bridge_status_publishers': 1,
                  'final_publishers': 1, 'final_subscribers': 1}
        result.update(updates)
        return result

    def evaluate(self, policy, steady=10.1, ros=100.1, counts=None, enabled=True):
        return policy.evaluate(steady, ros, self.counts() if counts is None else counts, enabled)

    def assert_stopped(self, policy, **kwargs):
        state, output = self.evaluate(policy, **kwargs)
        self.assertTrue(state.startswith('STOP_'), state)
        self.assertEqual(output, (0.0, 0.0))
        return state

    def test_fresh_forward_yaw_and_zero_remain_exact(self):
        for x, z in ((.07, .08), (-.07, -.08), (0., 0.), (0., .01), (.01, 0.)):
            with self.subTest(x=x, z=z):
                p = self.healthy()
                self.assertTrue(p.accept_command(100.01, 'vehicle', (x, 0, 0, 0, 0, z),
                                                  10.01, 100.01))
                self.assertEqual(self.evaluate(p), ('READY', (x, z)))

    def test_preview_does_not_require_final_graph(self):
        p = self.healthy()
        self.assertEqual(self.evaluate(p, counts=self.counts(final_publishers=0,
                         final_subscribers=0), enabled=False), ('READY_PREVIEW', (.07, .08)))

    def test_each_unused_axis_rejected_and_clears_previous_command(self):
        for axis in (1, 2, 3, 4):
            with self.subTest(axis=axis):
                p = self.healthy()
                values = [.07, 0, 0, 0, 0, .08]
                values[axis] = .01
                self.assertFalse(p.accept_command(100.01, 'vehicle', values, 10.01, 100.01))
                self.assert_stopped(p)

    def test_nonfinite_on_every_axis_rejected(self):
        for axis in range(6):
            for bad in (math.nan, math.inf, -math.inf):
                with self.subTest(axis=axis, bad=bad):
                    p = self.healthy()
                    values = [0.] * 6
                    values[axis] = bad
                    self.assertFalse(p.accept_command(100.01, 'vehicle', values, 10.01, 100.01))
                    self.assert_stopped(p)

    def test_wrong_or_missing_frame_rejected(self):
        for frame in ('', 'map', 'body', '/vehicle', 'base_link'):
            p = self.healthy()
            self.assertFalse(p.accept_command(100.01, frame, (0.,) * 6, 10.01, 100.01))
            self.assert_stopped(p)

    def test_old_future_zero_nonfinite_stamp_rejected(self):
        for stamp in (99.0, 100.2, 0., -1., math.nan, math.inf):
            with self.subTest(stamp=stamp):
                p = self.healthy()
                self.assertFalse(p.accept_command(stamp, 'vehicle', (0.,) * 6, 10.01, 100.01))
                self.assert_stopped(p)

    def test_replay_and_out_of_order_commands_rejected(self):
        for stamp in (100., 99.99):
            p = self.healthy()
            self.assertFalse(p.accept_command(stamp, 'vehicle', (0.,) * 6, 10.01, 100.01))
            self.assert_stopped(p)
            self.assertTrue(p.accept_command(100.02, 'vehicle', (0.,) * 6, 10.02, 100.02))
            self.assertEqual(self.evaluate(p), ('READY', (0., 0.)))

    def test_speed_and_yaw_bounds_reject_instead_of_clip(self):
        for values in ((.101, 0, 0, 0, 0, 0), (-.101, 0, 0, 0, 0, 0),
                       (0, 0, 0, 0, 0, .101), (0, 0, 0, 0, 0, -.101)):
            p = self.healthy()
            self.assertFalse(p.accept_command(100.01, 'vehicle', values, 10.01, 100.01))
            self.assert_stopped(p)

    def test_higher_competition_limits_pass_exactly_but_overlimits_stop(self):
        for x, z in ((.12, .20), (-.12, -.20), (.005, .006), (0., 0.)):
            with self.subTest(x=x, z=z):
                p = self.healthy(max_speed=.12, max_yaw_rate=.20)
                self.assertTrue(p.accept_command(100.01, 'vehicle', (x, 0, 0, 0, 0, z),
                                                  10.01, 100.01))
                self.assertEqual(self.evaluate(p), ('READY', (x, z)))
        for x, z in ((.12001, 0.), (-.12001, 0.), (0., .20001), (0., -.20001)):
            with self.subTest(x=x, z=z):
                p = self.healthy(max_speed=.12, max_yaw_rate=.20)
                self.assertFalse(p.accept_command(100.01, 'vehicle', (x, 0, 0, 0, 0, z),
                                                   10.01, 100.01))
                self.assert_stopped(p)

    def test_command_has_independent_receive_and_source_timeouts(self):
        p = self.healthy()
        # Keep sensor health current while command alone ages out.
        for kind in p.TIMEOUTS:
            p.observe(kind, 10.4)
        self.assert_stopped(p, steady=10.4, ros=100.1)
        self.assert_stopped(p, steady=10.1, ros=100.4)
        self.assert_stopped(p, steady=9.9, ros=100.1)
        self.assert_stopped(p, steady=10.1, ros=99.8)

    def test_every_health_input_stale_or_invalid_stops(self):
        for kind, timeout in GatePolicy.TIMEOUTS.items():
            for invalid in (False, True):
                with self.subTest(kind=kind, invalid=invalid):
                    p = self.healthy()
                    p.observe(kind, 10.0 if invalid else 10.1 - timeout - .01,
                              valid=not invalid)
                    state = self.assert_stopped(p)
                    self.assertEqual(state, 'STOP_' + kind.upper() + '_STALE_OR_INVALID')

    def test_new_source_samples_must_be_fresh_and_healthy(self):
        for kind in ('raw', 'terrain', 'odom'):
            for stamp in (100.2, 0., math.nan):
                with self.subTest(kind=kind, stamp=stamp):
                    p = self.healthy()
                    p.observe(kind, 10.01, True, stamp, 100.01)
                    self.assert_stopped(p)
                    p.observe(kind, 10.02, True, 100.02, 100.02)
                    self.assertEqual(self.evaluate(p)[0], 'READY')
            p = self.healthy()
            p.observe(kind, 10.01, True, 100.01, 102.)
            self.assert_stopped(p)
            p = self.healthy()
            p.observe(kind, 10.01, False, 100., 100.01)
            self.assert_stopped(p)

    def test_delayed_or_duplicate_sensor_preserves_newer_without_extending_deadline(self):
        for kind in ('raw', 'terrain', 'odom'):
            for stamp in (100., 99.99, 98.):
                with self.subTest(kind=kind, stamp=stamp):
                    p = self.healthy()
                    self.assertFalse(p.observe(kind, 10.1, True, stamp, 100.1))
                    self.assertEqual(p.inputs[kind], 10.)
                    self.assertEqual(p.last_stamp[kind], 100.)
                    self.assertEqual(self.evaluate(p)[0], 'READY')
                    elapsed = p.TIMEOUTS[kind] + .01
                    steady, ros = 10. + elapsed, 100. + elapsed
                    for other in ('ready', 'raw', 'terrain', 'odom'):
                        if other != kind:
                            p.observe(other, steady, True, ros, ros)
                    p.bridge({'dry_run': True, 'connected': False,
                              'cmd_vel_topic': '/wheeled_nav/cmd_vel'}, steady)
                    p.accept_command(ros, 'vehicle', (.07, 0, 0, 0, 0, .08), steady, ros)
                    self.assertEqual(self.assert_stopped(p, steady=steady, ros=ros),
                                     'STOP_' + kind.upper() + '_STALE_OR_INVALID')

    def test_source_age_is_not_extended_by_recent_receipt(self):
        # This raw sample is valid on receipt, but has only 10 ms of its
        # source lifetime left. A fresh reception must not grant another .5 s.
        p = GatePolicy()
        for kind in ('ready', 'terrain', 'odom'):
            p.observe(kind, 10., True, 100., 100.)
        p.observe('raw', 10., True, 99.51, 100.)
        p.bridge({'dry_run': True, 'connected': False,
                  'cmd_vel_topic': '/wheeled_nav/cmd_vel'}, 10.)
        p.accept_command(100., 'vehicle', (.07, 0, 0, 0, 0, .08), 10., 100.)
        self.assertEqual(self.evaluate(p, steady=10., ros=100.)[0], 'READY')
        self.assertEqual(self.assert_stopped(p, steady=10.02, ros=100.02),
                         'STOP_RAW_STALE_OR_INVALID')
        self.assertFalse(p.reset(10.02, self.counts(), 100.02)[0])

    def test_stop_latches_until_clear_healthy_reset_and_new_command(self):
        p = self.healthy()
        p.stop('stop', True)
        self.assertEqual(self.assert_stopped(p), 'STOP_LATCHED')
        self.assertFalse(p.reset(10.1, self.counts())[0])
        p.stop('stop', False)
        p.stop('emergency', True)
        self.assertFalse(p.reset(10.1, self.counts())[0])
        p.stop('emergency', False)
        p.observe('raw', 10.1, False)
        self.assertFalse(p.reset(10.1, self.counts())[0])
        p.observe('raw', 10.1, True, 100.1, 100.1)
        self.assertTrue(p.reset(10.1, self.counts())[0])
        self.assert_stopped(p)
        self.assertTrue(p.accept_command(100.11, 'vehicle', (.04, 0, 0, 0, 0, .03),
                                          10.11, 100.11))
        self.assertEqual(self.evaluate(p, steady=10.12, ros=100.12), ('READY', (.04, .03)))

    def test_graph_cardinality_at_candidate_status_and_final(self):
        for key in self.counts():
            for count in (0, 2):
                with self.subTest(key=key, count=count):
                    self.assert_stopped(self.healthy(), counts=self.counts(**{key: count}))

    def test_planner_feedback_requires_explicit_second_final_subscriber(self):
        p = self.healthy(expected_final_subscribers=2)
        self.assertEqual(self.evaluate(p, counts=self.counts(final_subscribers=2))[0], 'READY')
        for count in (0, 1, 3):
            self.assertEqual(self.assert_stopped(p, counts=self.counts(final_subscribers=count)),
                             'STOP_FINAL_TOPIC_GRAPH')
        for expected in (0, 3, True, False):
            with self.assertRaises(ValueError):
                GatePolicy(expected_final_subscribers=expected)

    def test_dry_run_feedback_must_match_topic_and_mode(self):
        for status in (None, {}, {'dry_run': False, 'connected': True,
                       'cmd_vel_topic': '/wheeled_nav/cmd_vel'},
                       {'dry_run': True, 'cmd_vel_topic': '/cmd_vel'}):
            p = self.healthy()
            p.bridge(status, 10.01)
            self.assert_stopped(p)
        self.assertEqual(self.evaluate(self.healthy())[0], 'READY')

    def test_usb_disconnect_and_reconnect_require_reset(self):
        p = self.healthy(dry=False)
        self.assertEqual(self.evaluate(p)[0], 'READY')
        p.bridge({'dry_run': False, 'connected': False,
                  'cmd_vel_topic': '/wheeled_nav/cmd_vel', 'state': 'NO_USB'}, 10.01)
        self.assertEqual(self.assert_stopped(p), 'STOP_LATCHED')
        self.assertFalse(p.reset(10.02, self.counts())[0])
        p.bridge({'dry_run': False, 'connected': True,
                  'cmd_vel_topic': '/wheeled_nav/cmd_vel', 'state': 'STOP/watchdog'}, 10.03)
        self.assertEqual(self.assert_stopped(p), 'STOP_LATCHED')
        self.assertTrue(p.reset(10.04, self.counts())[0])
        self.assert_stopped(p)
        self.assertTrue(p.accept_command(100.05, 'vehicle', (.07, 0, 0, 0, 0, .08),
                                          10.05, 100.05))
        self.assertEqual(self.evaluate(p)[0], 'READY')

    def test_real_bridge_status_loss_latches(self):
        p = self.healthy(dry=False)
        p.observe('bridge', 9.0)
        self.assertEqual(self.assert_stopped(p), 'STOP_LATCHED')

    def test_invalid_commissioning_bounds_refused(self):
        for key in ('max_speed', 'max_yaw_rate'):
            overlimit = 3.001 if key == 'max_speed' else 1.001
            for value in (0., -.1, overlimit, math.inf, math.nan):
                with self.subTest(key=key, value=value):
                    with self.assertRaises(ValueError):
                        GatePolicy(**{key: value})


if __name__ == '__main__':
    unittest.main(verbosity=2)
