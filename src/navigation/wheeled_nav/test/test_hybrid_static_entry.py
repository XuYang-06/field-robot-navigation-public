"""Exercise shell forwarding and expand real ROS launch actions without starting nodes.

Run directly with Python; the launch checks require the sourced NX ROS overlays.
WHEELED_STATIC_TEST_ROOT can point at a staged source tree for offline review.
"""
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch


ROOT = Path(os.environ.get('WHEELED_STATIC_TEST_ROOT', Path(__file__).resolve().parents[4]))
STATIC = 'start_wheeled_hybrid_static_navigation.sh'
DYNAMIC = 'start_wheeled_hybrid_navigation.sh'
ASTAR2D = 'start_wheeled_astar2d_navigation.sh'


class ShellEntryTests(unittest.TestCase):
    def test_real_entry_map_selection_ignores_legacy_go2_environment(self):
        if subprocess.run(['/usr/bin/python3', '-c', 'import yaml'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode:
            self.skipTest('The real launcher requires system Python with PyYAML')
        env = {**os.environ, 'GO2_MAP_PATH': '/old/go2/incorrect.pcd',
               'WHEELED_CONFIG': str(ROOT / 'src/navigation/wheeled_nav/config/wheeled_hybrid_competition.yaml'),
               'WHEELED_LIVOX_CONFIG': str(ROOT / 'src/navigation/wheeled_nav/config/MID360_wheeled_config.json'),
               'MID360_HOST_CIDR': ''}
        for wheel_map, arguments, expected in (
            ('', [], str(ROOT / 'maps/clean_with_route.pcd')),
            ('/wheel/chosen.pcd', [], '/wheel/chosen.pcd'),
            ('/wheel/chosen.pcd', ['pcd_path:=/explicit/current.pcd'], '/explicit/current.pcd'),
        ):
            with self.subTest(expected=expected):
                result = subprocess.run([str(ROOT / 'scripts' / ASTAR2D),
                    '--dry-run', '--check-config', *arguments],
                    env={**env, 'WHEELED_MAP_PATH': wheel_map}, capture_output=True,
                    text=True, timeout=15)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn('轮式导航地图：' + expected + '\n', result.stdout)
                self.assertIn('未检查网口、地图或 USB', result.stdout)

    def invoke(self, entry, arguments):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            scripts = root / 'scripts'
            scripts.mkdir()
            for name in (STATIC, DYNAMIC, ASTAR2D):
                shutil.copy2(ROOT / 'scripts' / name, scripts / name)
            lower = scripts / 'start_pcd_far_navigation_wheeled.sh'
            lower.write_text('#!/usr/bin/env bash\nprintf "%s\\0" "$@" > "$CAPTURE_ARGUMENTS"\n'
                             'printf "%s" "$WHEELED_NAV_OVERLAY" > "$CAPTURE_OVERLAY"\n')
            lower.chmod(0o755)
            capture = root / 'arguments'
            result = subprocess.run([str(scripts / entry), *arguments],
                env={**os.environ, 'CAPTURE_ARGUMENTS': str(capture),
                     'CAPTURE_OVERLAY': str(root / 'overlay'),
                     'WHEELED_NAV_OVERLAY': '/old/install_hybrid' if entry == ASTAR2D else ''},
                text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=10)
            forwarded = (capture.read_bytes().rstrip(b'\0').decode().split('\0')
                         if capture.exists() else None)
            result.overlay = (root / 'overlay').read_text() if (root / 'overlay').exists() else ''
            return result, forwarded

    def test_static_motion_and_dry_run_forward_through_both_entries(self):
        for flag, enabled, dry in [('--motion', 'true', 'false'), ('--dry-run', 'false', 'true')]:
            with self.subTest(flag=flag):
                result, arguments = self.invoke(STATIC, [flag, 'start_rviz:=false'])
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(arguments, ['local_planner:=hybrid', 'static_map_only:=true',
                    'enable_motion:=' + enabled, 'bridge_dry_run:=' + dry, 'start_rviz:=false'])

    def test_static_mode_cannot_be_overridden(self):
        for override in ('static_map_only:=false', 'static_map_only:=true', 'static_map_only:='):
            with self.subTest(override=override):
                result, arguments = self.invoke(STATIC, ['--motion', override])
                self.assertEqual(result.returncode, 2)
                self.assertIsNone(arguments, 'Rejected override reached the lower launcher')

    def test_dynamic_entry_does_not_force_static_mode(self):
        for flag, enabled, dry in [('--motion', 'true', 'false'), ('--dry-run', 'false', 'true')]:
            with self.subTest(flag=flag):
                result, arguments = self.invoke(DYNAMIC, [flag])
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(arguments, ['local_planner:=hybrid',
                    'enable_motion:=' + enabled, 'bridge_dry_run:=' + dry])

    def test_astar2d_uses_static_mode_and_separate_installation(self):
        for flag, enabled, dry in [('--motion', 'true', 'false'), ('--dry-run', 'false', 'true')]:
            result, arguments = self.invoke(ASTAR2D, [flag])
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(arguments, ['local_planner:=hybrid', 'static_map_only:=true',
                'planning_algorithm:=astar2d', 'enable_motion:=' + enabled, 'bridge_dry_run:=' + dry])
            self.assertTrue(result.overlay.endswith('/install_astar2d'), result.overlay)

    def test_astar2d_entry_rejects_algorithm_override(self):
        result, arguments = self.invoke(ASTAR2D, ['planning_algorithm:=hybrid'])
        self.assertEqual(result.returncode, 2)
        self.assertIsNone(arguments)


class LaunchWiringTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import launch_ros.actions  # noqa: F401
            import launch_xml  # noqa: F401
        except ImportError as error:
            raise unittest.SkipTest('Source the NX ROS overlays for real launch expansion: ' + str(error))

    def expand(self, static=None, planner='hybrid', algorithm=None):
        from launch import LaunchContext
        from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
        from launch_ros.actions import Node

        filename = ROOT / 'src/bringup/vehicle_simulator/launch/system_real_robot_pcd_far_navigation_wheeled.launch.py'
        spec = importlib.util.spec_from_file_location('static_entry_under_test', filename)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        context = LaunchContext()
        with tempfile.TemporaryDirectory() as directory:
            bridge = Path(directory) / 'bridge.py'
            bridge.write_text('# Offline readable bridge fixture; never executed.\n')
            context.launch_configurations.update({
                'wheeled_config': str(ROOT / 'src/navigation/wheeled_nav/config/wheeled_hybrid_competition.yaml'),
                'wheeled_livox_config': str(ROOT / 'src/navigation/wheeled_nav/config/MID360_wheeled_config.json'),
                'bridge_path': str(bridge), 'local_planner': planner,
                'enable_motion': 'false', 'bridge_dry_run': 'true', 'start_rviz': 'false',
            })
            if static is not None:
                context.launch_configurations['static_map_only'] = static
            if algorithm is not None:
                context.launch_configurations['planning_algorithm'] = algorithm
            pending = list(module.generate_launch_description().entities)
            nodes = []
            # Only declarations and construction callbacks execute. Guard process
            # actions too, so a future callback cannot accidentally start hardware.
            with patch.object(ExecuteProcess, 'execute', side_effect=AssertionError('Process execution is forbidden')):
                with patch.object(Node, 'execute', side_effect=AssertionError('Node execution is forbidden')):
                    while pending:
                        action = pending.pop(0)
                        if isinstance(action, Node):
                            if action.condition is None or action.condition.evaluate(context):
                                nodes.append(action)
                        elif isinstance(action, DeclareLaunchArgument):
                            action.execute(context)
                        elif isinstance(action, OpaqueFunction):
                            pending[0:0] = action.execute(context) or []
            return context, nodes

    @staticmethod
    def executable(node):
        # Foxy exposes the node name only after process execution; inspect its
        # already-constructed executable and normalized parameter payload instead.
        return node._Node__node_executable

    def parameters(self, context, node):
        from launch_ros.utilities import evaluate_parameters
        result = {}
        for values in evaluate_parameters(context, node._Node__parameters):
            if isinstance(values, dict):
                result.update(values)
        return result

    def assert_wiring(self, static):
        context, nodes = self.expand('true' if static else None)
        by_executable = {self.executable(node): node for node in nodes}
        required = {'livox_ros_driver2_node', 'livox_mid360_adapter', 'pointlio_mapping',
                    'initial_localizer_node', 'terrainAnalysis', 'hybrid_planner',
                    'hybrid_follower.py', 'wheeled_command_gate', 'wheeled_terrain_hazards'}
        self.assertTrue(required.issubset(by_executable), required - set(by_executable))
        grid_nodes = [name for name in by_executable if name.startswith('go2_grid_planner')]
        self.assertEqual(grid_nodes, [] if static else ['go2_grid_planner_unified'])
        self.assertEqual(context.launch_configurations['static_map_only'], 'true' if static else 'false')
        planner = self.parameters(context, by_executable['hybrid_planner'])
        gate = self.parameters(context, by_executable['wheeled_command_gate'])
        self.assertIs(planner['static_map_only'], static)
        from launch.utilities import perform_substitutions
        remaps={perform_substitutions(context,k):perform_substitutions(context,v)
                for k,v in by_executable['hybrid_planner']._Node__remappings}
        self.assertEqual(remaps['/far_pcd_terrain_adapter/terrain_cloud'],'/wheeled_nav/planning_terrain')
        terrain=self.parameters(context,by_executable['wheeled_terrain_hazards'])
        self.assertAlmostEqual(terrain['sensor_height'],.85)
        self.assertEqual(planner['planning_algorithm'], 'hybrid')
        self.assertEqual(gate['expected_final_subscribers'], 1 if static else 2)
        self.assertEqual(len([n for n in nodes if self.executable(n) == 'hybrid_follower.py']), 1)

    def test_static_launch_keeps_localization_and_follower_without_shared_producer(self):
        self.assert_wiring(True)

    def test_default_dynamic_launch_keeps_shared_producer_and_two_subscribers(self):
        self.assert_wiring(False)

    def test_static_mode_rejects_other_planners(self):
        for planner in ('grid', 'cmu'):
            with self.subTest(planner=planner), self.assertRaisesRegex(ValueError, 'requires.*hybrid'):
                self.expand('true', planner)

    def test_astar2d_keeps_follower_and_precise_radius(self):
        context, nodes = self.expand('true', algorithm='astar2d')
        by_executable = {self.executable(node): node for node in nodes}
        planner = self.parameters(context, by_executable['hybrid_planner'])
        self.assertEqual(planner['planning_algorithm'], 'astar2d')
        self.assertTrue(planner['static_map_only'])
        self.assertTrue(planner['allow_spin_in_place'])
        self.assertFalse(planner['allow_reverse'])
        self.assertAlmostEqual(planner['planning_radius'], .26)
        self.assertIn('hybrid_follower.py', by_executable)
        follower = self.parameters(context, by_executable['hybrid_follower.py'])
        gate = self.parameters(context, by_executable['wheeled_command_gate'])
        self.assertAlmostEqual(follower['min_spin_command_yaw_rate'], .15)
        self.assertAlmostEqual(follower['max_spin_yaw_rate'], .45)
        self.assertAlmostEqual(follower['max_yaw_rate'], .30)
        self.assertAlmostEqual(gate['max_yaw_rate'], .30)
        self.assertFalse(any(name.startswith('go2_grid_planner') for name in by_executable))

    def test_unknown_algorithm_and_incompatible_chain_are_rejected(self):
        with self.assertRaisesRegex(ValueError, 'planning_algorithm'):
            self.expand('true', algorithm='astar_typo')
        with self.assertRaisesRegex(ValueError, 'astar2d requires'):
            self.expand(planner='grid', algorithm='astar2d')


if __name__ == '__main__':
    unittest.main(verbosity=2)
