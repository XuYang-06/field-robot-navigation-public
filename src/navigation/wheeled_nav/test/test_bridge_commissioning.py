#!/usr/bin/env python3
"""Offline commissioning schema tests; no ROS, USB, or calibrated-speed claim."""
from copy import deepcopy
import importlib.util
import math
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[4]
SPEC = importlib.util.spec_from_file_location('bridge_commissioning_under_test', ROOT /
    'src/bringup/vehicle_simulator/launch/wheeled_bridge_profile.py')
HELPER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(HELPER)


class CommissioningBridgeTests(unittest.TestCase):
    @staticmethod
    def profile():
        return {'motion_mode': 'commissioning', 'max_speed': .10, 'max_yaw_rate': .10,
                'calibration_confirmed': False, 'bridge_calibration': None,
                'bridge_test_mapping': {
                    'max_linear_x': .20, 'max_angular_z': .35,
                    'raw_drive_max': .10, 'raw_turn_max': .20,
                    'forward_gain': 7.8125, 'backward_gain': 6.25,
                    'left_gain': 2., 'right_gain': 1.69,
                    'raw_drive_limit': .40, 'raw_turn_limit': .12,
                    'drive_sign': -1., 'turn_sign': -1.}}

    @classmethod
    def enhanced_profile(cls):
        profile = cls.profile()
        profile.update(commissioning_stage='enhanced', max_speed=.20, max_yaw_rate=.30)
        profile['bridge_test_mapping'].update(raw_drive_limit=.80, raw_turn_limit=.36)
        return profile

    def test_explicit_trial_returns_twelve_parameters_without_claiming_calibration(self):
        profile = self.profile()
        before = deepcopy(profile)
        result = HELPER.resolve_bridge_parameters(profile, True)
        self.assertEqual(set(result), set(HELPER.BRIDGE_PARAMETERS))
        self.assertEqual(result, profile['bridge_test_mapping'])
        self.assertEqual(profile, before)
        self.assertFalse(profile['calibration_confirmed'])
        self.assertIsNone(profile['bridge_calibration'])
        self.assertNotIn('validated_max_speed', result)
        self.assertNotIn('validated_max_yaw_rate', result)
        self.assertEqual(HELPER.resolve_bridge_parameters(profile, False), result)

    def test_original_normalization_and_direction_gains_produce_expected_raw_caps(self):
        profile = self.profile()
        mapping = HELPER.resolve_bridge_parameters(profile, True)
        cases = [( .10, 0., 0., -.390625),
                 (-.10, 0., 0.,  .312500),
                 (0., .10, -.1142857142857143, 0.),
                 (0., -.10, .09657142857142858, 0.),
                 (0., 0., 0., 0.)]
        for x, z, expected_turn, expected_drive in cases:
            drive = (mapping['drive_sign'] * x / mapping['max_linear_x'] *
                     mapping['raw_drive_max'] * mapping['forward_gain' if x >= 0 else 'backward_gain'])
            turn = (mapping['turn_sign'] * z / mapping['max_angular_z'] *
                    mapping['raw_turn_max'] * mapping['left_gain' if z >= 0 else 'right_gain'])
            with self.subTest(x=x, z=z):
                self.assertAlmostEqual(drive, expected_drive)
                self.assertAlmostEqual(turn, expected_turn)
                self.assertLessEqual(abs(drive), mapping['raw_drive_limit'])
                self.assertLessEqual(abs(turn), mapping['raw_turn_limit'])

    def test_higher_nominal_or_raw_bounds_refused(self):
        for key, value in (('max_speed', .10001), ('max_yaw_rate', .10001)):
            profile = self.profile()
            profile[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                HELPER.resolve_bridge_parameters(profile, True)
        for key, value in (('raw_drive_limit', .40001), ('raw_turn_limit', .12001)):
            profile = self.profile()
            profile['bridge_test_mapping'][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                HELPER.resolve_bridge_parameters(profile, True)

    def test_initial_stage_is_the_unchanged_default(self):
        profile = self.profile()
        expected = HELPER.resolve_bridge_parameters(profile, True)
        profile['commissioning_stage'] = 'initial'
        self.assertEqual(HELPER.resolve_bridge_parameters(profile, True), expected)
        for stage in (None, True, 1, [], {}, '', 'Enhanced', 'competition'):
            profile['commissioning_stage'] = stage
            with self.subTest(stage=stage), self.assertRaisesRegex(ValueError, 'commissioning_stage'):
                HELPER.resolve_bridge_parameters(profile, True)

    def test_enhanced_stage_requires_explicit_selection_and_preserves_initial_bounds(self):
        for stage in (None, 'initial'):
            profile = self.enhanced_profile()
            if stage is None:
                del profile['commissioning_stage']
            else:
                profile['commissioning_stage'] = stage
            with self.subTest(stage=stage), self.assertRaisesRegex(ValueError, 'initial nominal'):
                HELPER.resolve_bridge_parameters(profile, True)
        # The faster stage cannot leak its raw allowance to the initial stage.
        profile = self.enhanced_profile()
        profile.update(commissioning_stage='initial', max_speed=.10, max_yaw_rate=.10)
        with self.assertRaisesRegex(ValueError, 'initial raw'):
            HELPER.resolve_bridge_parameters(profile, True)

    def test_enhanced_stage_remains_unverified_and_unsaturated_at_its_limits(self):
        profile = self.enhanced_profile()
        before = deepcopy(profile)
        mapping = HELPER.resolve_bridge_parameters(profile, True)
        self.assertEqual(HELPER.resolve_bridge_parameters(profile, False), mapping)
        self.assertEqual(set(mapping), set(HELPER.BRIDGE_PARAMETERS))
        self.assertEqual(profile, before)
        self.assertIs(profile['calibration_confirmed'], False)
        self.assertIsNone(profile['bridge_calibration'])
        cases = [( .20, 0., 0., -.78125),
                 (-.20, 0., 0.,  .625),
                 (0., .30, -.3428571428571429, 0.),
                 (0., -.30, .2897142857142857, 0.),
                 (.20, .30, -.3428571428571429, -.78125)]
        for x, z, expected_turn, expected_drive in cases:
            drive = (mapping['drive_sign'] * x / mapping['max_linear_x'] *
                     mapping['raw_drive_max'] * mapping['forward_gain' if x >= 0 else 'backward_gain'])
            turn = (mapping['turn_sign'] * z / mapping['max_angular_z'] *
                    mapping['raw_turn_max'] * mapping['left_gain' if z >= 0 else 'right_gain'])
            with self.subTest(x=x, z=z):
                self.assertAlmostEqual(drive, expected_drive)
                self.assertAlmostEqual(turn, expected_turn)
                self.assertLessEqual(abs(drive), mapping['raw_drive_limit'])
                self.assertLessEqual(abs(turn), mapping['raw_turn_limit'])

    def test_enhanced_stage_still_rejects_excess_or_saturating_limits(self):
        for key, value in (('max_speed', .20001), ('max_yaw_rate', .30001)):
            profile = self.enhanced_profile()
            profile[key] = value
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, 'enhanced nominal'):
                HELPER.resolve_bridge_parameters(profile, True)
        for key, value in (('raw_drive_limit', .80001), ('raw_turn_limit', .36001)):
            profile = self.enhanced_profile()
            profile['bridge_test_mapping'][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                HELPER.resolve_bridge_parameters(profile, True)
        for key, value in (('raw_drive_limit', .78), ('raw_turn_limit', .34)):
            profile = self.enhanced_profile()
            profile['bridge_test_mapping'][key] = value
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, 'saturates'):
                HELPER.resolve_bridge_parameters(profile, True)

    def test_enhanced_stage_cannot_change_signs_gains_or_claim_calibration(self):
        for key, value in (('drive_sign', 1.), ('turn_sign', 1.), ('forward_gain', 8.),
                           ('left_gain', 2.1), ('max_linear_x', 1.4)):
            profile = self.enhanced_profile()
            profile['bridge_test_mapping'][key] = value
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, 'preserve'):
                HELPER.resolve_bridge_parameters(profile, True)
        profile = self.enhanced_profile()
        profile['calibration_confirmed'] = True
        with self.assertRaisesRegex(ValueError, 'calibration_confirmed=false'):
            HELPER.resolve_bridge_parameters(profile, True)
        profile = self.enhanced_profile()
        profile['bridge_calibration'] = profile['bridge_test_mapping']
        with self.assertRaisesRegex(ValueError, 'bridge_calibration=null'):
            HELPER.resolve_bridge_parameters(profile, True)

    def test_lower_caps_must_still_cover_each_direction_without_saturation(self):
        for key, value in (('raw_drive_limit', .38), ('raw_turn_limit', .11)):
            profile = self.profile()
            profile['bridge_test_mapping'][key] = value
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, 'saturates'):
                HELPER.resolve_bridge_parameters(profile, True)
        profile = self.profile()
        profile.update(max_speed=.05, max_yaw_rate=.05)
        profile['bridge_test_mapping'].update(raw_drive_limit=.20, raw_turn_limit=.06)
        result = HELPER.resolve_bridge_parameters(profile, True)
        self.assertEqual(result['max_linear_x'], .20)
        self.assertEqual(result['max_angular_z'], .35)

    def test_trial_cannot_masquerade_as_confirmed_or_validated_mapping(self):
        for flag in (True, None, 0, 'false'):
            profile = self.profile()
            profile['calibration_confirmed'] = flag
            with self.subTest(flag=flag), self.assertRaises(ValueError):
                HELPER.resolve_bridge_parameters(profile, True)
        for calibration in ({}, self.profile()['bridge_test_mapping']):
            profile = self.profile()
            profile['bridge_calibration'] = calibration
            with self.assertRaises(ValueError):
                HELPER.resolve_bridge_parameters(profile, True)
        for key in ('validated_max_speed', 'validated_max_yaw_rate', 'unexpected_gain'):
            profile = self.profile()
            profile['bridge_test_mapping'][key] = .1
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, 'Unknown'):
                HELPER.resolve_bridge_parameters(profile, True)

    def test_trial_requires_complete_mapping_with_finite_nonboolean_values(self):
        for key in HELPER.BRIDGE_PARAMETERS:
            profile = self.profile()
            del profile['bridge_test_mapping'][key]
            with self.subTest(missing=key), self.assertRaises(ValueError):
                HELPER.resolve_bridge_parameters(profile, True)
            for value in (True, math.nan, math.inf, '0.1'):
                profile = self.profile()
                profile['bridge_test_mapping'][key] = value
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    HELPER.resolve_bridge_parameters(profile, True)
        profile = self.profile()
        del profile['bridge_test_mapping']
        with self.assertRaises(ValueError):
            HELPER.resolve_bridge_parameters(profile, True)

    def test_trial_does_not_rewrite_or_invert_the_existing_bridge_mapping(self):
        changes = {'max_linear_x': 1.5625, 'max_angular_z': 1.40,
                   'raw_drive_max': .0128, 'raw_turn_max': .05,
                   'forward_gain': 1., 'backward_gain': 1.,
                   'left_gain': 1., 'right_gain': 1., 'drive_sign': 1., 'turn_sign': 1.}
        for key, value in changes.items():
            profile = self.profile()
            profile['bridge_test_mapping'][key] = value
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, 'preserve'):
                HELPER.resolve_bridge_parameters(profile, True)

    def test_existing_calibrated_mode_never_implicitly_uses_trial_mapping(self):
        profile = self.profile()
        del profile['motion_mode']
        self.assertEqual(HELPER.resolve_bridge_parameters(profile, False), {})
        with self.assertRaisesRegex(ValueError, 'bridge_calibration'):
            HELPER.resolve_bridge_parameters(profile, True)


if __name__ == '__main__':
    unittest.main(verbosity=2)
