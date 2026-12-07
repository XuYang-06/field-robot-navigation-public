#!/usr/bin/env python3
"""Pure wheel profile regressions. Fixture geometry is synthetic, not measured.

Requires PyYAML, but never imports ROS, starts navigation, or touches serial.
"""
import importlib.util
import math
from pathlib import Path
import tempfile
import unittest

import yaml


SOURCE_ROOT = Path(__file__).resolve().parents[4]
HELPER_PATH = (SOURCE_ROOT / 'src/bringup/vehicle_simulator/launch/'
               'wheeled_navigation_profile.py')
SPEC = importlib.util.spec_from_file_location('wheeled_profile_under_test', HELPER_PATH)
HELPER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(HELPER)
ACTUAL_CONFIG = SOURCE_ROOT / 'src/navigation/wheeled_nav/config/wheeled_base.yaml'


class WheeledProfileTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix='wheeled_profile_test_')
        self.addCleanup(self.directory.cleanup)
        self.config = Path(self.directory.name) / 'synthetic_only.yaml'

    @staticmethod
    def fixture():
        # Complete invented mounting/filter data exists only in this temporary
        # regression fixture; it must never be installed as a robot profile.
        return {
            'base_length': .58, 'base_width': .50, 'footprint_margin': .03,
            'sensor_offset_x': .12, 'sensor_offset_y': -.04,
            'robot_ground_offset': .30,
            'mid360_roll': 0., 'mid360_pitch': 0., 'mid360_yaw': .10,
            'mid360_x': .12, 'mid360_y': -.04, 'mid360_z': .30,
            'raw_min_rel_z': -.28, 'raw_max_rel_z': .90, 'raw_min_range': .03,
            'terrain_min_rel_z': -.35, 'terrain_max_rel_z': 1.,
            'ground_height_tolerance': .03, 'max_step_height': .04,
            'max_slope': .15, 'free_height': .06, 'obstacle_height': .12,
            'obstacle_max_height': .80, 'max_speed': .10, 'max_yaw_rate': .10,
            'can_spin_in_place': True, 'geometry_confirmed': True,
            'calibration_confirmed': True, 'stm32_watchdog_confirmed': True,
            'bridge_calibration': {
                'max_linear_x': 3., 'max_angular_z': 2.,
                'raw_drive_max': .5, 'raw_turn_max': .5,
                'forward_gain': 1., 'backward_gain': 1., 'left_gain': 1., 'right_gain': 1.,
                'raw_drive_limit': .8, 'raw_turn_limit': .5,
                'drive_sign': -1., 'turn_sign': -1.,
                'validated_max_speed': 3., 'validated_max_yaw_rate': 1.,
            },
        }

    def write(self, profile):
        self.config.write_text(yaml.safe_dump({'wheeled_base': profile}), encoding='utf-8')
        return self.config

    def load(self, profile, enabled=False, dry=True):
        return HELPER.load_wheeled_profile(self.write(profile), enabled, dry)

    def assert_applied_radius(self, profile, expected):
        planner, adapter, bridge, far = ({'preserved': 17} for _ in range(4))
        HELPER.apply_wheeled_navigation_profile(profile, planner, adapter, bridge, far)
        radius_fields = (
            (planner, ('grid.inflation_radius', 'raw.forward_half_width', 'raw.turning_half_width')),
            (adapter, ('global_route.body_clearance_radius',
                       'global_route.preferred_clearance_radius',
                       'dynamic_obstacles.clearance_radius')),
            (bridge, ('planning_radius',)),
            (far, ('native_path_clearance',)),
        )
        for parameters, keys in radius_fields:
            for key in keys:
                with self.subTest(key=key):
                    self.assertEqual(parameters[key], expected)
        self.assertEqual(far['robot_dim'], 2. * expected)
        self.assertEqual(planner['robot.platform'], 'wheeled')
        self.assertTrue(planner['raw.turning_use_planning_radius'])
        self.assertEqual(planner['unified_route.minimum_speed'], 0.)
        self.assertEqual(planner['unified_route.minimum_yaw_rate'], 0.)
        self.assertFalse(planner['control.allow_reverse'])
        for parameters in (planner, adapter, bridge, far):
            self.assertEqual(parameters['preserved'], 17)

    def test_explicit_point_three_radius_is_exact_across_all_components(self):
        fixture = self.fixture()
        fixture['planning_radius_override'] = .30
        profile = self.load(fixture, enabled=True)
        self.assertEqual(profile['planning_radius'], .30)
        self.assertAlmostEqual(profile['body_circumscribed_radius'], math.hypot(.29, .25))
        self.assertIs(profile['planning_radius_covers_body'], False)
        self.assertEqual(profile['base_length'], .58)
        self.assertEqual(profile['base_width'], .50)
        self.assertEqual(profile['footprint_margin'], .03)
        self.assertGreaterEqual(profile['footprint_margin'], 0.)
        self.assert_applied_radius(profile, .30)

    def test_absent_or_null_override_uses_body_half_diagonal_plus_margin(self):
        expected = math.hypot(.29, .25) + .03
        self.assertAlmostEqual(expected, .413, places=3)
        for explicit_null in (False, True):
            fixture = self.fixture()
            if explicit_null:
                fixture['planning_radius_override'] = None
            with self.subTest(explicit_null=explicit_null):
                profile = self.load(fixture)
                self.assertAlmostEqual(profile['planning_radius'], expected)
                self.assertAlmostEqual(profile['body_circumscribed_radius'], math.hypot(.29, .25))
                self.assertIs(profile['planning_radius_covers_body'], True)
                self.assertEqual(profile['footprint_margin'], .03)
                self.assert_applied_radius(profile, profile['planning_radius'])

    def test_override_range_endpoints_and_larger_radius_metadata(self):
        for radius in (.25, .28, .30, .60):
            fixture = self.fixture()
            fixture['planning_radius_override'] = radius
            profile = self.load(fixture)
            self.assertEqual(profile['planning_radius'], radius)
            self.assertIs(profile['planning_radius_covers_body'], radius >= math.hypot(.29, .25))
            self.assert_applied_radius(profile, radius)

    def test_higher_competition_limits_propagate_without_speed_or_yaw_floor(self):
        fixture = self.fixture()
        fixture.update(planning_radius_override=.30, max_speed=1.40, max_yaw_rate=1.00)
        profile = self.load(fixture, enabled=True)
        planner = {}
        HELPER.apply_wheeled_navigation_profile(profile, planner=planner)
        self.assertEqual(profile['max_speed'], 1.40)
        self.assertEqual(profile['max_yaw_rate'], 1.00)
        self.assertEqual(planner['control.max_speed'], 1.40)
        self.assertEqual(planner['control.max_yaw_rate'], 1.00)
        self.assertGreaterEqual(planner['global_route.lookahead'], 3.)
        self.assertGreaterEqual(planner['raw.forward_max_x'], 3.)
        self.assertGreaterEqual(planner['raw.guard_radius'], 3.)
        self.assertEqual(planner['unified_route.minimum_speed'], 0.)
        self.assertEqual(planner['unified_route.minimum_yaw_rate'], 0.)
        self.assert_applied_radius(profile, .30)

    def test_high_speed_refuses_short_detection_or_route_ranges(self):
        for key, value in (('raw_forward_max_x', 1.25), ('raw_guard_radius', 2.5),
                           ('route_check_horizon', 1.2)):
            with self.subTest(key=key):
                fixture = self.fixture()
                fixture.update(planning_radius_override=.30, max_speed=1.4, max_yaw_rate=1.)
                fixture[key] = value
                with self.assertRaises(ValueError):
                    self.load(fixture)

    def test_motion_requires_explicit_speed_mapping_even_with_confirmed_flags(self):
        fixture = self.fixture()
        fixture.update(planning_radius_override=.30, max_speed=1.4, max_yaw_rate=1.,
                       bridge_calibration=None)
        self.assertEqual(self.load(fixture)['bridge_parameters'], {})
        with self.assertRaisesRegex(ValueError, 'bridge_calibration'):
            self.load(fixture, enabled=True)

    def test_invalid_override_refused_without_rewriting_geometry(self):
        for value in (True, False, math.nan, math.inf, -math.inf, -.1, 0.,
                      .249999, .600001, '0.30', [], {}):
            with self.subTest(value=value):
                fixture = self.fixture()
                fixture['planning_radius_override'] = value
                with self.assertRaises(ValueError):
                    self.load(fixture)
                self.assertEqual(fixture['base_length'], .58)
                self.assertEqual(fixture['base_width'], .50)
                self.assertEqual(fixture['footprint_margin'], .03)

    def test_override_does_not_bypass_invalid_dimensions_or_negative_margin(self):
        for key, value in (('base_length', 0.), ('base_width', -.5),
                           ('base_width', True), ('footprint_margin', -.01),
                           ('sensor_offset_x', math.nan), ('robot_ground_offset', 0.),
                           ('ground_height_tolerance', .30), ('max_speed', 3.001),
                           ('max_yaw_rate', 1.001), ('free_height', .12),
                           ('obstacle_max_height', .10)):
            with self.subTest(key=key, value=value):
                fixture = self.fixture()
                fixture['planning_radius_override'] = .30
                fixture[key] = value
                with self.assertRaises(ValueError):
                    self.load(fixture)

    def test_override_does_not_bypass_missing_mount_or_motion_confirmations(self):
        for key in ('sensor_offset_x', 'mid360_z', 'raw_min_rel_z'):
            fixture = self.fixture()
            fixture['planning_radius_override'] = .30
            fixture[key] = None
            with self.subTest(missing=key), self.assertRaises(ValueError):
                self.load(fixture)
        for key in ('geometry_confirmed', 'calibration_confirmed',
                    'stm32_watchdog_confirmed', 'can_spin_in_place'):
            fixture = self.fixture()
            fixture['planning_radius_override'] = .30
            fixture[key] = False
            with self.subTest(unconfirmed=key), self.assertRaises(ValueError):
                self.load(fixture, enabled=True)

    def test_repository_device_profile_preserves_limits_and_refuses_unknown_terrain(self):
        profile = yaml.safe_load(ACTUAL_CONFIG.read_text(encoding='utf-8'))['wheeled_base']
        self.assertEqual(profile['base_length'], .58)
        self.assertEqual(profile['base_width'], .50)
        self.assertEqual(profile['planning_radius_override'], .30)
        self.assertEqual(profile['max_speed'], 1.40)
        self.assertEqual(profile['max_yaw_rate'], 1.00)
        self.assertIsNone(profile['bridge_calibration'])
        self.assertGreaterEqual(profile['footprint_margin'], 0.)
        self.assertIs(profile['geometry_confirmed'], False)
        self.assertTrue(any(profile.get(key) is None for key in
                            ('raw_min_rel_z', 'terrain_min_rel_z', 'max_step_height')))
        for enabled in (False, True):
            with self.subTest(enabled=enabled), self.assertRaisesRegex(ValueError,
                    'measurements|configured|raw_min_rel_z|terrain_min_rel_z'):
                HELPER.load_wheeled_profile(ACTUAL_CONFIG, enabled, True)

    def test_self_filter_defaults_disabled_without_inventing_body_heights(self):
        fixture = self.fixture()
        profile = self.load(fixture)
        self.assertIs(profile['self_filter_enabled'], False)
        self.assertEqual(HELPER.wheeled_self_filter_parameters(profile),
                         {'filter_box_enabled': False, 'self_filter_surface_path': ''})
        for name in ('wheeled_base.yaml', 'wheeled_preview.yaml'):
            document = yaml.safe_load(ACTUAL_CONFIG.with_name(name).read_text())
            self.assertEqual(HELPER.wheeled_self_filter_parameters(document['wheeled_base']),
                             {'filter_box_enabled': False, 'self_filter_surface_path': ''})

    def test_self_filter_uses_physical_body_in_sensor_coordinates(self):
        fixture = self.fixture()
        fixture.update(self_filter_enabled=True, self_filter_body_z_min=.02,
                       self_filter_body_z_max=.25)
        parameters = HELPER.wheeled_self_filter_parameters(self.load(fixture))
        self.assertIs(parameters.pop('filter_box_enabled'), True)
        self.assertEqual(parameters.pop('self_filter_surface_path'), '')
        expected = dict(x_filter_min=-.41, x_filter_max=.17,
                        y_filter_min=-.21, y_filter_max=.29,
                        z_filter_min=-.28, z_filter_max=-.05)
        for key, value in expected.items():
            self.assertAlmostEqual(parameters[key], value)
        # Collision inflation has no authority to delete additional returns.
        fixture.update(planning_radius_override=.6, footprint_margin=.2)
        changed = HELPER.wheeled_self_filter_parameters(self.load(fixture))
        changed.pop('filter_box_enabled')
        changed.pop('self_filter_surface_path')
        self.assertEqual(parameters, changed)
        # Moving the sensor changes the mask coordinates, not physical size.
        fixture.update(sensor_offset_x=-.2, sensor_offset_y=.3, robot_ground_offset=.5)
        moved = HELPER.wheeled_self_filter_parameters(self.load(fixture))
        self.assertAlmostEqual(moved['x_filter_min'] + fixture['sensor_offset_x'], -.29)
        self.assertAlmostEqual(moved['x_filter_max'] + fixture['sensor_offset_x'], .29)
        self.assertAlmostEqual(moved['y_filter_min'] + fixture['sensor_offset_y'], -.25)
        self.assertAlmostEqual(moved['y_filter_max'] + fixture['sensor_offset_y'], .25)
        self.assertAlmostEqual(moved['z_filter_min'] + fixture['robot_ground_offset'], .02)
        self.assertAlmostEqual(moved['z_filter_max'] + fixture['robot_ground_offset'], .25)

    def test_self_filter_refuses_unknown_or_unsafe_geometry(self):
        fixture = self.fixture()
        fixture.update(self_filter_enabled=True, self_filter_body_z_min=.02,
                       self_filter_body_z_max=.25)
        for key, value in (('self_filter_enabled', 'true'), ('self_filter_enabled', 1),
                           ('self_filter_body_z_min', None), ('self_filter_body_z_min', math.nan),
                           ('self_filter_body_z_min', True), ('self_filter_body_z_min', 0.),
                           ('self_filter_body_z_min', -.01), ('self_filter_body_z_min', .25),
                           ('self_filter_body_z_max', math.inf), ('self_filter_body_z_max', -.1),
                           ('self_filter_body_z_max', .301), ('base_length', 0.),
                           ('base_width', -1.), ('sensor_offset_y', math.nan)):
            changed = dict(fixture)
            changed[key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                self.load(changed)

    def test_surface_mask_path_resolves_relative_to_profile_not_process_cwd(self):
        fixture = self.fixture()
        surface = Path(self.directory.name) / 'sampled_surface.json'
        surface.write_text('{}')  # Full schema/mount validation belongs to the adapter.
        fixture['self_filter_surface_path'] = surface.name
        profile = self.load(fixture)
        self.assertEqual(profile['self_filter_surface_path'], str(surface.resolve()))
        parameters = HELPER.wheeled_self_filter_parameters(profile)
        self.assertFalse(parameters['filter_box_enabled'])
        self.assertEqual(parameters['self_filter_surface_path'], str(surface.resolve()))
        fixture['self_filter_surface_path'] = str(surface.resolve())
        self.assertEqual(self.load(fixture)['self_filter_surface_path'], str(surface.resolve()))
        for invalid in ('absent_mask.json', str(Path(self.directory.name)), None, True, [], 12):
            fixture['self_filter_surface_path'] = invalid
            with self.subTest(value=invalid), self.assertRaises(ValueError):
                self.load(fixture)


if __name__ == '__main__':
    unittest.main(verbosity=2)
