#!/usr/bin/env python3
"""Pure bridge schema/capacity tests; all numerical calibration is synthetic.

These tests provide no hardware velocity measurement or executable USB command.
"""
import importlib.util
import math
from pathlib import Path
import unittest


SOURCE_ROOT = Path(__file__).resolve().parents[4]
HELPER_PATH = (SOURCE_ROOT / 'src/bringup/vehicle_simulator/launch/'
               'wheeled_bridge_profile.py')
SPEC = importlib.util.spec_from_file_location('bridge_profile_under_test', HELPER_PATH)
HELPER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(HELPER)


class BridgeProfileTests(unittest.TestCase):
    @staticmethod
    def fixture():
        # Deliberately invented normalized mapping for SOFTWARE tests only.
        # This must never be written to a real device configuration.
        return {'max_speed': 1.4, 'max_yaw_rate': 1.0,
                'reported_base_max_speed': 3.0, 'calibration_confirmed': True,
                'bridge_calibration': {
                    'max_linear_x': 3., 'max_angular_z': 2.,
                    'raw_drive_max': .5, 'raw_turn_max': .5,
                    'forward_gain': 1., 'backward_gain': 1.,
                    'left_gain': 1., 'right_gain': 1.,
                    'raw_drive_limit': .8, 'raw_turn_limit': .5,
                    'drive_sign': -1., 'turn_sign': -1.,
                    'validated_max_speed': 1.4, 'validated_max_yaw_rate': 1.,
                }}

    def test_missing_mapping_allows_only_zero_output_preview(self):
        for missing in (False, True):
            profile = self.fixture()
            if missing:
                del profile['bridge_calibration']
            else:
                profile['bridge_calibration'] = None
            self.assertEqual(HELPER.resolve_bridge_parameters(profile, False), {})
            with self.assertRaisesRegex(ValueError, 'bridge_calibration'):
                HELPER.resolve_bridge_parameters(profile, True)

    def test_synthetic_highspeed_mapping_returns_only_twelve_ros_parameters(self):
        profile = self.fixture()
        result = HELPER.resolve_bridge_parameters(profile, True)
        self.assertEqual(set(result), set(HELPER.BRIDGE_PARAMETERS))
        self.assertEqual(len(result), 12)
        self.assertNotIn('validated_max_speed', result)
        self.assertNotIn('validated_max_yaw_rate', result)
        self.assertNotIn('reported_base_max_speed', result)
        self.assertEqual(result['drive_sign'], -1.)
        self.assertEqual(result['turn_sign'], -1.)
        self.assertEqual(result['max_linear_x'], 3.)
        self.assertEqual(result['max_angular_z'], 2.)
        self.assertAlmostEqual(1.4 / result['max_linear_x'] * result['raw_drive_max'] *
                               result['forward_gain'], .2333333333333333)
        self.assertEqual(1. / result['max_angular_z'] * result['raw_turn_max'] *
                         result['left_gain'], .25)
        self.assertEqual(HELPER.resolve_bridge_parameters(profile, False), result)

    def test_every_mapping_field_and_validation_declaration_is_required(self):
        for key in HELPER.BRIDGE_PARAMETERS + HELPER.VALIDATION_METADATA:
            with self.subTest(missing=key):
                profile = self.fixture()
                del profile['bridge_calibration'][key]
                with self.assertRaisesRegex(ValueError, key):
                    HELPER.resolve_bridge_parameters(profile, True)
        for value in ({}, [], 'max_speed=3'):
            profile = self.fixture()
            profile['bridge_calibration'] = value
            with self.assertRaises(ValueError):
                HELPER.resolve_bridge_parameters(profile, False)
        profile = self.fixture()
        profile['bridge_calibration']['forward_gian'] = 1.
        with self.assertRaisesRegex(ValueError, 'Unknown'):
            HELPER.resolve_bridge_parameters(profile, True)

    def test_calibration_numbers_must_be_finite_positive_and_not_booleans(self):
        for key in HELPER.BRIDGE_PARAMETERS + HELPER.VALIDATION_METADATA:
            if key in ('drive_sign', 'turn_sign'):
                continue
            for bad in (True, False, 0., -.1, math.nan, math.inf, '1.0'):
                with self.subTest(key=key, bad=bad):
                    profile = self.fixture()
                    profile['bridge_calibration'][key] = bad
                    with self.assertRaises(ValueError):
                        HELPER.resolve_bridge_parameters(profile, True)

    def test_raw_protocol_limits_and_signs_are_enforced(self):
        for key, bad in (('raw_drive_max', .80001), ('raw_drive_limit', .80001),
                         ('raw_turn_max', .50001), ('raw_turn_limit', .50001)):
            profile = self.fixture()
            profile['bridge_calibration'][key] = bad
            with self.subTest(key=key), self.assertRaises(ValueError):
                HELPER.resolve_bridge_parameters(profile, True)
        for key in ('drive_sign', 'turn_sign'):
            for bad in (0., 2., -2., True, math.nan, math.inf):
                profile = self.fixture()
                profile['bridge_calibration'][key] = bad
                with self.subTest(key=key, bad=bad), self.assertRaises(ValueError):
                    HELPER.resolve_bridge_parameters(profile, True)

    def test_input_capacity_and_validated_range_must_cover_navigation(self):
        for key, bad in (('max_linear_x', 1.39), ('max_angular_z', .99),
                         ('validated_max_speed', 1.39), ('validated_max_yaw_rate', .99)):
            profile = self.fixture()
            profile['bridge_calibration'][key] = bad
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                HELPER.resolve_bridge_parameters(profile, True)
        # A reported 3 m/s top speed and a confirmation flag do not fill in
        # missing SI-to-serial calibration or validation declarations.
        profile = self.fixture()
        profile['bridge_calibration'] = None
        with self.assertRaises(ValueError):
            HELPER.resolve_bridge_parameters(profile, True)
        for key in ('max_speed', 'max_yaw_rate'):
            for bad in (True, 0., math.nan):
                profile = self.fixture()
                profile[key] = bad
                with self.subTest(key=key, bad=bad), self.assertRaises(ValueError):
                    HELPER.resolve_bridge_parameters(profile, True)

    def test_each_direction_is_checked_for_output_saturation(self):
        for key in ('forward_gain', 'backward_gain', 'left_gain', 'right_gain'):
            profile = self.fixture()
            profile['bridge_calibration'][key] = 4.
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, 'saturates'):
                HELPER.resolve_bridge_parameters(profile, True)
        profile = self.fixture()
        profile['bridge_calibration']['forward_gain'] = .8 / (1.4 / 3. * .5)
        result = HELPER.resolve_bridge_parameters(profile, True)
        self.assertAlmostEqual(1.4 / 3. * .5 * result['forward_gain'], .8)

    def test_motion_mode_must_be_an_explicit_boolean(self):
        for mode in ('false', 'true', 0, 1, None):
            with self.subTest(mode=mode), self.assertRaises(ValueError):
                HELPER.resolve_bridge_parameters(self.fixture(), mode)


if __name__ == '__main__':
    unittest.main(verbosity=2)
