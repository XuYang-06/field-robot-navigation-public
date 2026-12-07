#!/usr/bin/env python3
"""Validate generated wheel profiles through the real C++ constructor and timers.

Only one planner runs in localhost domain 195. There are no goals, sensor
publishers, motion gates, hardware drivers, or USB processes.
"""
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

os.environ['ROS_DOMAIN_ID'] = '195'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
import yaml


ROOT = Path(__file__).resolve().parents[4]
HELPER_PATH = ROOT / 'src/bringup/vehicle_simulator/launch/wheeled_navigation_profile.py'
SPEC = importlib.util.spec_from_file_location('wheel_parameter_profile', HELPER_PATH)
PROFILE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(PROFILE)
CONFIG = ROOT / 'src/navigation/wheeled_nav/config/wheeled_hybrid_competition.yaml'


class WheeledParametersROS(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        default = ROOT / 'install_wheeled/go2_ground_nav/lib/go2_ground_nav/go2_grid_planner_unified'
        cls.executable = os.environ.get('GO2_GRID_PLANNER_EXEC', str(default))
        if not os.path.isfile(cls.executable):
            raise RuntimeError('Set GO2_GRID_PLANNER_EXEC to the built C++ planner')
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def parameters(self, radius):
        document = yaml.safe_load(CONFIG.read_text())
        data = document['wheeled_base']
        data['planning_radius_override'] = radius
        if data.get('self_filter_surface_path'):
            data['self_filter_surface_path'] = str(
                (CONFIG.parent / data['self_filter_surface_path']).resolve())
        with tempfile.TemporaryDirectory(prefix='wheel_parameters_') as directory:
            filename = Path(directory) / 'profile.yaml'
            filename.write_text(yaml.safe_dump(document))
            profile = PROFILE.load_wheeled_profile(filename, enable_motion=False, bridge_dry_run=True)
        parameters = {}
        PROFILE.apply_wheeled_navigation_profile(profile, planner=parameters)
        # The actual Hybrid stack starts this same shared-obstacle role. No
        # synthetic inputs are necessary to prove its publication timers run.
        parameters.update({'local_priority.enabled':True, 'unified_route.enabled':True,
                           'global_route.path_topic':'/synthetic_unused_route',
                           'global_route.static_terrain_topic':'/synthetic_unused_terrain'})
        return parameters

    @staticmethod
    def stop(process):
        if process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL)
                process.wait(timeout=3)

    def assert_publication_cycles(self, parameters):
        with tempfile.TemporaryDirectory(prefix='wheel_cpp_parameters_') as directory:
            filename = Path(directory) / 'parameters.yaml'
            filename.write_text(yaml.safe_dump({'/**':{'ros__parameters':parameters}}))
            with tempfile.TemporaryFile(mode='w+') as log:
                node = rclpy.create_node('wheel_parameters_observer')
                commands,clouds,statuses = [],[],[]
                node.create_subscription(TwistStamped,'/go2_ground_nav/cmd_vel_raw',commands.append,10)
                node.create_subscription(PointCloud2,'/go2_ground_nav/shared_obstacles',clouds.append,10)
                node.create_subscription(String,'/go2_ground_nav/control_status',statuses.append,10)
                process = subprocess.Popen([self.executable,'--ros-args','--params-file',str(filename)],
                    stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                try:
                    deadline = time.monotonic()+7.
                    while (len(commands)<3 or len(clouds)<3 or not statuses) and time.monotonic()<deadline:
                        if process.poll() is not None:
                            break
                        rclpy.spin_once(node,timeout_sec=.05)
                    log.seek(0)
                    detail = log.read()
                    self.assertIsNone(process.poll(),detail)
                    self.assertGreaterEqual(len(commands),3,detail)
                    self.assertGreaterEqual(len(clouds),3,detail)
                    self.assertTrue(statuses,detail)
                    for messages in (commands,clouds):
                        stamps = [m.header.stamp.sec*10**9+m.header.stamp.nanosec for m in messages]
                        self.assertGreater(stamps[-1]-stamps[0],100_000_000)
                        self.assertTrue(all(a<b for a,b in zip(stamps,stamps[1:])))
                    self.assertTrue(all(m.twist.linear.x==0. and m.twist.angular.z==0.
                                        for m in commands),'No-goal startup must remain stationary')
                    self.assertTrue(all(m.height==0 and m.width==0 for m in clouds),
                                    'No-input producer must not claim a healthy empty scene')
                finally:
                    self.stop(process)
                    node.destroy_node()

    def assert_cpp_rejects(self, parameters):
        with tempfile.TemporaryDirectory(prefix='wheel_cpp_rejection_') as directory:
            filename = Path(directory) / 'parameters.yaml'
            filename.write_text(yaml.safe_dump({'/**':{'ros__parameters':parameters}}))
            result = subprocess.run([self.executable,'--ros-args','--params-file',str(filename)],
                stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=5)
        self.assertNotEqual(result.returncode,0,result.stdout)
        self.assertIn('unsafe grid or speed parameters',result.stdout)

    def test_generated_profiles_enter_real_publication_cycles(self):
        for radius in (.25,.28,.30,.60):
            with self.subTest(radius=radius):
                self.assert_publication_cycles(self.parameters(radius))

    def test_each_wheel_dimension_below_profile_minimum_is_rejected(self):
        for name in ('grid.inflation_radius','raw.forward_half_width','raw.turning_half_width'):
            with self.subTest(parameter=name):
                parameters = self.parameters(.28)
                # Bypass the Python boundary to exercise the C++ boundary.
                parameters[name] = .249999
                self.assert_cpp_rejects(parameters)

    def test_ordinary_go2_keeps_its_existing_minimum(self):
        # Only radius differs from Go2 defaults, so another wheel-only setting
        # cannot accidentally explain this required rejection.
        self.assert_cpp_rejects({'robot.platform':'go2','competition.enabled':False,
                                 'grid.inflation_radius':.28})


if __name__ == '__main__':
    unittest.main(verbosity=2)
