"""Real command-chain trial must not assert that calibration is complete."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[4]
SPEC = importlib.util.spec_from_file_location(
    'motion_trial_profile', ROOT / 'src/bringup/vehicle_simulator/launch/wheeled_navigation_profile.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)
CONFIG = ROOT / 'src/navigation/wheeled_nav/config/wheeled_motion_test.yaml'
ENHANCED_CONFIG = CONFIG.with_name('wheeled_motion_test_enhanced.yaml')


class MotionTrialProfileTests(unittest.TestCase):
    def load_modified(self, config=CONFIG, **changes):
        document = yaml.safe_load(config.read_text())
        # Keep the existing mask resolvable when the test profile moves to a
        # temporary directory; failures must exercise the changed parameter.
        mask = document['wheeled_base'].get('self_filter_surface_path')
        if mask:
            document['wheeled_base']['self_filter_surface_path'] = str(
                (config.parent / mask).resolve())
        document['wheeled_base'].update(changes)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'profile.yaml'
            path.write_text(yaml.safe_dump(document))
            return MODULE.load_wheeled_profile(path, True, False)

    def test_trial_enables_final_chain_without_falsifying_calibration(self):
        for dry_run in (True, False):
            profile = MODULE.load_wheeled_profile(CONFIG, True, dry_run)
            self.assertEqual(profile['motion_mode'], 'commissioning')
            self.assertIs(profile['geometry_confirmed'], False)
            self.assertIs(profile['calibration_confirmed'], False)
            self.assertIsNone(profile['bridge_calibration'])
            self.assertEqual(profile['max_speed'], .10)
            self.assertEqual(profile['max_yaw_rate'], .10)
            self.assertEqual(profile['bridge_parameters']['raw_drive_limit'], .40)
            self.assertEqual(profile['bridge_parameters']['raw_turn_limit'], .12)
            self.assertEqual(profile['planning_radius'], .30)

    def test_enhanced_trial_loads_without_claiming_calibrated_speed(self):
        for dry_run in (True, False):
            profile = MODULE.load_wheeled_profile(ENHANCED_CONFIG, True, dry_run)
            self.assertEqual(profile['motion_mode'], 'commissioning')
            self.assertEqual(profile['commissioning_stage'], 'enhanced')
            self.assertIs(profile['geometry_confirmed'], False)
            self.assertIs(profile['calibration_confirmed'], False)
            self.assertIsNone(profile['bridge_calibration'])
            self.assertEqual(profile['max_speed'], .20)
            self.assertEqual(profile['max_yaw_rate'], .30)
            self.assertEqual(profile['bridge_parameters']['raw_drive_limit'], .80)
            self.assertEqual(profile['bridge_parameters']['raw_turn_limit'], .36)

    def test_enhanced_trial_keeps_current_geometry_mask_and_controller_mapping(self):
        initial = MODULE.load_wheeled_profile(CONFIG, True, False)
        enhanced = MODULE.load_wheeled_profile(ENHANCED_CONFIG, True, False)
        self.assertEqual(enhanced.pop('commissioning_stage'), 'enhanced')
        for profile in (initial, enhanced):
            for key in ('max_speed', 'max_yaw_rate'):
                profile.pop(key)
            for key in ('bridge_test_mapping', 'bridge_parameters'):
                profile[key].pop('raw_drive_limit')
                profile[key].pop('raw_turn_limit')
        self.assertEqual(enhanced, initial)

    def test_enhanced_trial_cannot_exceed_its_bounds_or_skip_required_checks(self):
        for values, expected in (
                ({'commissioning_stage': 'initial'}, 'initial nominal'),
                ({'commissioning_stage': 'unknown'}, 'commissioning_stage'),
                ({'max_speed': .20001}, 'enhanced nominal'),
                ({'max_yaw_rate': .30001}, 'enhanced nominal'),
                # 1 m route horizon (competition mode A) would reject 1.4 m/s first;
                # restore 3 m so this case still exercises the enhanced speed bound.
                ({'max_speed': 1.4, 'route_check_horizon': 3.0}, 'enhanced nominal'),
                ({'calibration_confirmed': True}, 'calibration_confirmed=false'),
                ({'stm32_watchdog_confirmed': False}, 'stm32_watchdog_confirmed'),
                ({'sensor_offset_x': None}, 'sensor_offset_x')):
            with self.subTest(values=values), self.assertRaisesRegex(ValueError, expected):
                self.load_modified(config=ENHANCED_CONFIG, **values)

    def test_trial_retains_required_hardware_and_geometry_inputs(self):
        for values in ({'stm32_watchdog_confirmed': False},
                       {'can_spin_in_place': False},
                       {'sensor_offset_x': None},
                       {'raw_min_rel_z': None}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                self.load_modified(**values)

    def test_trial_self_filter_matches_sampled_body_with_measured_margin(self):
        # 2026-10-22: a self return at body (0.29-0.30, -0.10) m, 0.66-0.68 m
        # high escaped the base-outline box; the trial adds an explicit 5 cm
        # XY margin and a 0.75 m top. Planning radius is unchanged.
        profile = MODULE.load_wheeled_profile(CONFIG, True, True)
        self.assertIs(profile['self_filter_enabled'], True)
        parameters = MODULE.wheeled_self_filter_parameters(profile)
        self.assertIs(parameters['filter_box_enabled'], True)
        for name, value in dict(x_filter_min=-.64, x_filter_max=.04,
                                y_filter_min=-.50, y_filter_max=.10,
                                z_filter_min=-.83, z_filter_max=-.10).items():
            self.assertAlmostEqual(parameters[name], value)
        self.assertEqual(profile['raw_min_range'], .12)
        self.assertEqual(profile['planning_radius'], .30)
        self.assertIs(profile['geometry_confirmed'], False)

    def test_terrain_reuses_exact_adapter_prism_and_preserves_terrain_thresholds(self):
        xml = ROOT / 'src/perception/terrain_analysis/launch/terrain_analysis.launch'
        for config in (CONFIG, ENHANCED_CONFIG):
            profile = MODULE.load_wheeled_profile(config, True, True)
            adapter = MODULE.wheeled_self_filter_parameters(profile)
            terrain = MODULE.wheeled_terrain_parameters(xml, profile)
            self.assertIs(terrain['self_filter.enabled'], True)
            for axis in 'xyz':
                for side in ('min', 'max'):
                    self.assertEqual(terrain[f'self_filter.{axis}_{side}'],
                                     adapter[f'{axis}_filter_{side}'])
            self.assertEqual(terrain['self_filter.max_pose_skew_sec'], .02)
            self.assertEqual(terrain['self_filter.max_source_age_sec'], .25)
            self.assertNotIn('self_filter_surface_path', terrain)
            disabled = dict(profile, self_filter_enabled=False)
            legacy = MODULE.wheeled_terrain_parameters(xml, disabled)
            self.assertIs(legacy['self_filter.enabled'], False)
            self.assertEqual({k: v for k, v in terrain.items() if not k.startswith('self_filter.')},
                             {k: v for k, v in legacy.items() if not k.startswith('self_filter.')})
            self.assertEqual(terrain['decayTime'], 2.)
            self.assertEqual(terrain['noDecayDis'], 0.)
            self.assertEqual(terrain['dropHeightThre'], profile['max_step_height'])
            self.assertEqual(terrain['dropObstacleHeight'], profile['obstacle_height'] + .10)

    def test_trial_cannot_be_promoted_to_competition_speed(self):
        for values in ({'max_speed': 1.4}, {'max_yaw_rate': 1.0},
                       {'calibration_confirmed': True}, {'motion_mode': 'unknown'}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                self.load_modified(**values)

    def test_original_entries_still_require_commissioning(self):
        for name in ('wheeled_base.yaml', 'wheeled_preview.yaml'):
            path = CONFIG.with_name(name)
            with self.subTest(name=name), self.assertRaises(ValueError):
                MODULE.load_wheeled_profile(path, True, False)

    def test_unarmed_mode_cannot_open_usb(self):
        with self.assertRaises(ValueError):
            MODULE.load_wheeled_profile(CONFIG, False, False)


if __name__ == '__main__':
    unittest.main(verbosity=2)
