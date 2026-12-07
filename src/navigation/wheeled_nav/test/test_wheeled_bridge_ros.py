#!/usr/bin/env python3
"""Bounded localhost ROS regression using only rostoc dry-run output.

Run after sourcing the installed workspace. This refuses any domain except 223,
any non-localhost discovery, and any RMW except Fast DDS. It never opens USB,
starts the real navigation pipeline, or publishes a Unitree motion request.
"""
import argparse
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-root', required=True, type=Path)
    parser.add_argument('--install-base', type=Path,
                        help='Installed overlay; defaults to SOURCE_ROOT/install_wheeled')
    parser.add_argument('--bridge', type=Path, default=Path('/home/cvir/ros2_bridge/rostoc.py'))
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--competition-speed', action='store_true',
                        help='SOFTWARE ONLY: test 1.4 m/s + 1 rad/s with an invented normalized '
                             'mapping, forced dry run; this is not physical calibration')
    parser.add_argument('--motion-test-profile', type=Path,
                        help='Exercise the bounded commissioning device mapping; USB stays unopened')
    args = parser.parse_args()
    if args.competition_speed and args.motion_test_profile:
        parser.error('--competition-speed and --motion-test-profile are mutually exclusive')
    expected = {'ROS_DOMAIN_ID': '223', 'ROS_LOCALHOST_ONLY': '1',
                'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp'}
    for key, value in expected.items():
        if os.environ.get(key) != value:
            raise SystemExit('ISOLATION GUARD: %s must equal %s' % (key, value))
    for key in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
                'CYCLONEDDS_URI', 'ROS_DISCOVERY_SERVER'):
        if os.environ.get(key):
            raise SystemExit('ISOLATION GUARD: unset ' + key)
    install_base = args.install_base or args.source_root / 'install_wheeled'
    gate = install_base / 'wheeled_nav/lib/wheeled_nav/wheeled_command_gate'
    if not gate.is_file() or not args.bridge.is_file():
        raise SystemExit('Missing installed gate or original rostoc bridge')

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Bool, Int8, String
    from std_srvs.srv import Trigger

    args.output.mkdir(parents=True, exist_ok=True)
    report = {'passed': False, 'isolation': expected, 'physical_commands': 0,
              'bridge_forced_dry_run': True, 'installed_gate': str(gate),
              'expected_final_subscribers': 2, 'cases': []}
    cap_speed, cap_yaw = (1.4, 1.) if args.competition_speed else (.12, .20)
    # These invented values exercise the entire SI-command -> packet path.
    # They are never installed in a device profile or used with a real USB port.
    synthetic_bridge = ({'max_linear_x': 3., 'max_angular_z': 2.,
        'raw_drive_max': .5, 'raw_turn_max': .5,
        'forward_gain': 1., 'backward_gain': 1., 'left_gain': 1., 'right_gain': 1.,
        'raw_drive_limit': .8, 'raw_turn_limit': .5, 'drive_sign': -1., 'turn_sign': -1.}
        if args.competition_speed else {})
    report['profile_kind'] = ('synthetic_normalized_profile_only_no_physical_calibration'
                              if args.competition_speed else 'legacy_bridge_dry_run')
    report['synthetic_bridge_parameters'] = synthetic_bridge
    if args.motion_test_profile:
        helper = args.source_root / 'src/bringup/vehicle_simulator/launch/wheeled_navigation_profile.py'
        spec = importlib.util.spec_from_file_location('motion_trial_ros_profile', helper)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        profile = module.load_wheeled_profile(args.motion_test_profile, True, True)
        if profile['motion_mode'] != 'commissioning':
            raise SystemExit('--motion-test-profile requires the bounded commissioning mode')
        cap_speed, cap_yaw = profile['max_speed'], profile['max_yaw_rate']
        synthetic_bridge = profile['bridge_parameters']
        report['profile_kind'] = 'commissioning_device_mapping_forced_dry_run_not_physical_calibration'
        report['synthetic_bridge_parameters'] = {}
        report['commissioning_bridge_parameters'] = synthetic_bridge
    processes, logfiles = [], []
    deadline = time.monotonic() + 55.0
    rclpy.init(args=[])

    class Probe(Node):
        def __init__(self):
            super().__init__('wheeled_bridge_isolated_test')
            qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            self.qos = qos
            self.cmd = self.create_publisher(TwistStamped, '/wheeled_nav/cmd_vel_raw', qos)
            self.ready = self.create_publisher(Bool, '/localization_ready', 10)
            self.raw = self.create_publisher(PointCloud2, '/utlidar/transformed_cloud', qos)
            self.terrain = self.create_publisher(PointCloud2, '/terrain_map', qos)
            self.odom = self.create_publisher(Odometry, '/state_estimation', qos)
            self.stop_pub = self.create_publisher(Int8, '/stop', 10)
            self.stop_value = 0
            self.bridge_status = None
            self.bridge_received = 0.
            self.gate_status = None
            self.gate_received = 0.
            self.checked = None
            self.checked_received = 0.
            self.applied = None
            self.create_subscription(String, '/rostoc/status', self.on_bridge, qos)
            self.create_subscription(String, '/wheeled_nav/gate_status', self.on_gate, qos)
            self.create_subscription(TwistStamped, '/wheeled_nav/cmd_vel_checked',
                                     self.on_checked, qos)
            # The real planner observes applied commands to keep execution
            # feedback consistent. Reproduce that second subscriber strictly
            # inside this localhost-only, forced dry-run test domain.
            self.create_subscription(TwistStamped, '/wheeled_nav/cmd_vel',
                                     self.on_applied, qos)
            self.reset_client = self.create_client(Trigger, '/wheeled_nav/reset_stop_latch')
            self.next_send = 0.
            self.mode = 'healthy'
            self.raw_enabled = True
            self.inject_old_raw = False
            self.command_x, self.command_z = cap_speed, cap_yaw

        def on_bridge(self, msg):
            self.bridge_status = json.loads(msg.data)
            self.bridge_received = time.monotonic()

        def on_gate(self, msg):
            self.gate_status = json.loads(msg.data)
            self.gate_received = time.monotonic()

        def on_checked(self, msg):
            self.checked = (msg.twist.linear.x, msg.twist.angular.z)
            self.checked_received = time.monotonic()

        def on_applied(self, msg):
            self.applied = (msg.twist.linear.x, msg.twist.angular.z)

        def cloud(self, frame):
            msg = PointCloud2()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = frame
            msg.height, msg.width = 1, 1
            msg.point_step = msg.row_step = 12
            msg.is_bigendian, msg.is_dense = False, True
            msg.fields = [PointField(name=name, offset=4 * index,
                          datatype=PointField.FLOAT32, count=1)
                          for index, name in enumerate(('x', 'y', 'z'))]
            msg.data = struct.pack('<fff', 2.0, 0.0, 0.0)
            return msg

        def publish_inputs(self):
            self.ready.publish(Bool(data=True))
            if self.raw_enabled:
                self.raw.publish(self.cloud('body'))
                if self.inject_old_raw:
                    older = self.cloud('body')
                    older.header.stamp.sec -= 1
                    self.raw.publish(older)
            self.terrain.publish(self.cloud('map'))
            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = 'map'
            odom.child_frame_id = 'vehicle'
            odom.pose.pose.orientation.w = 1.0
            self.odom.publish(odom)
            self.stop_pub.publish(Int8(data=self.stop_value))
            if self.mode == 'none':
                return
            command = TwistStamped()
            command.header.stamp = self.get_clock().now().to_msg()
            command.header.frame_id = 'vehicle'
            command.twist.linear.x = self.command_x
            command.twist.angular.z = self.command_z
            if self.mode == 'lateral':
                command.twist.linear.y = .03
            elif self.mode == 'wrong_frame':
                command.header.frame_id = 'map'
            elif self.mode == 'stale_stamp':
                command.header.stamp.sec -= 2
            elif self.mode == 'zero':
                command.twist.linear.x = command.twist.angular.z = 0.
            self.cmd.publish(command)

        def pump(self):
            if time.monotonic() >= deadline:
                raise AssertionError('Test exceeded its 55-second internal deadline')
            for process in processes:
                if process.poll() is not None:
                    raise AssertionError('Child exited early with code %s' % process.returncode)
            if time.monotonic() >= self.next_send:
                self.publish_inputs()
                self.next_send = time.monotonic() + .05
            rclpy.spin_once(self, timeout_sec=.02)
            if self.count_publishers('/api/sport/request') != 0:
                raise AssertionError('Unexpected Sport publisher in isolated domain')
            if self.bridge_status is not None:
                status = self.bridge_status
                if status.get('dry_run') is not True or status.get('connected') is not False:
                    raise AssertionError('Bridge is not an unopened-USB dry run')
                if status.get('tx_frames') != 0:
                    raise AssertionError('Dry-run bridge claims a physical transmission')

        def wait_for(self, predicate, timeout=3.0):
            until = min(deadline, time.monotonic() + timeout)
            while time.monotonic() < until:
                self.pump()
                if predicate():
                    return
            raise AssertionError('Timed out; gate=%r bridge=%r checked=%r' %
                                 (self.gate_status, self.bridge_status, self.checked))

        def state(self):
            return (self.gate_status or {}).get('state', '')

        def moving(self):
            status = self.bridge_status or {}
            return (self.state() == 'READY' and self.checked is not None and
                    self.applied is not None and
                    self.count_subscribers('/wheeled_nav/cmd_vel') == 2 and
                    math.isclose(self.checked[0], self.command_x, abs_tol=1e-6) and
                    math.isclose(self.checked[1], self.command_z, abs_tol=1e-6) and
                    math.isclose(self.applied[0], self.command_x, abs_tol=1e-6) and
                    math.isclose(self.applied[1], self.command_z, abs_tol=1e-6) and
                    math.isclose(status.get('linear_x', 999), self.command_x, abs_tol=1e-6) and
                    math.isclose(status.get('angular_z', 999), self.command_z, abs_tol=1e-6) and
                    status.get('rx_commands', 0) > 0 and
                    status.get('simulated_frames', 0) > 0 and
                    status.get('saturated') is False and
                    status.get('raw_vx', 0) < 0 and status.get('raw_wz', 0) < 0 and
                    time.monotonic() - self.bridge_received < .6)

        def stopped(self, state, since):
            status = self.bridge_status or {}
            return (self.state() == state and self.gate_received >= since and
                    self.checked_received >= since and self.checked == (0., 0.) and
                    self.bridge_received >= since and
                    abs(status.get('raw_vx', 999)) < 1e-9 and
                    abs(status.get('raw_wz', 999)) < 1e-9)

        def reset(self):
            self.wait_for(lambda: self.reset_client.service_is_ready())
            future = self.reset_client.call_async(Trigger.Request())
            self.wait_for(future.done)
            return future.result()

    node = Probe()
    extra = None
    try:
        # Refuse to share the test command interface with pre-existing nodes.
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=.05)
        if (node.count_publishers('/wheeled_nav/cmd_vel_raw') != 1 or
                node.count_publishers('/wheeled_nav/cmd_vel') != 0 or
                node.count_subscribers('/wheeled_nav/cmd_vel') != 1 or
                node.count_publishers('/rostoc/status') != 0):
            raise AssertionError('Isolated test domain already contains control nodes')
        bridge_command = [sys.executable, str(args.bridge), '--ros-args', '-p', 'dry_run:=true',
                          '-p', 'cmd_vel_topic:=/wheeled_nav/cmd_vel', '-p', 'log_commands:=false']
        for key, value in synthetic_bridge.items():
            bridge_command.extend(['-p', key + ':=' + str(value)])
        commands = [
            [str(gate), '--ros-args', '-p', 'enable_motion:=true', '-p',
             'bridge_dry_run:=true', '-p', 'expected_final_subscribers:=2',
             '-p', 'max_speed:=' + str(cap_speed), '-p', 'max_yaw_rate:=' + str(cap_yaw)],
            bridge_command,
        ]
        for index, command in enumerate(commands):
            logfile = open(args.output / ('gate.log' if index == 0 else 'bridge.log'), 'w')
            logfiles.append(logfile)
            processes.append(subprocess.Popen(command, stdin=subprocess.DEVNULL,
                             stdout=logfile, stderr=subprocess.STDOUT, start_new_session=True))

        node.wait_for(node.moving, timeout=6.)
        if args.competition_speed:
            status = node.bridge_status
            if (not math.isclose(status['raw_wz'], -1.4 / 3. * .5, abs_tol=1e-6) or
                    not math.isclose(status['raw_vx'], -1. / 2. * .5, abs_tol=1e-6)):
                raise AssertionError('Synthetic high-speed raw packet mapping was truncated or changed')
            report['cases'].append('synthetic_1point4_mps_1radps_exact_raw_mapping_unsaturated')
        elif args.motion_test_profile:
            status = node.bridge_status
            if (not math.isclose(status['raw_wz'], -.390625, abs_tol=1e-6) or
                    not math.isclose(status['raw_vx'], -.1142857142857143, abs_tol=1e-6)):
                raise AssertionError('Commissioning mapping differs from the original bridge transfer')
            report['cases'].append('commissioning_point10_point10_original_mapping_unsaturated_dry_run')
        else:
            report['cases'].append('higher_limits_point12_point20_unsaturated_dry_run')
        report['higher_limits_bridge_status'] = dict(node.bridge_status)
        node.command_x, node.command_z = .07, .08
        node.wait_for(node.moving)
        report['cases'].append('fresh_forward_yaw_and_signed_dry_run_frames')
        node.inject_old_raw = True
        until = time.monotonic() + .8
        while time.monotonic() < until:
            node.pump()
            if node.state().startswith('STOP_'):
                raise AssertionError('Delayed raw sample revoked current healthy input')
        node.inject_old_raw = False
        node.wait_for(node.moving)
        report['cases'].append('out_of_order_raw_does_not_revoke_fresh_sample')
        for mode in ('lateral', 'wrong_frame', 'stale_stamp'):
            node.mode = mode
            begin = time.monotonic()
            node.wait_for(lambda: node.stopped('STOP_COMMAND_STALE_OR_INVALID', begin))
            report['cases'].append(mode + '_stops_output')
            node.mode = 'healthy'
            node.wait_for(node.moving)

        node.raw_enabled = False
        begin = time.monotonic()
        node.wait_for(lambda: node.stopped('STOP_RAW_STALE_OR_INVALID', begin))
        report['cases'].append('raw_sensor_loss_stops_output')
        node.raw_enabled = True
        node.wait_for(node.moving)

        node.stop_value = 1
        begin = time.monotonic()
        node.wait_for(lambda: node.stopped('STOP_LATCHED', begin))
        if node.reset().success:
            raise AssertionError('Reset accepted while stop remained asserted')
        node.stop_value = 0
        node.mode = 'none'
        # Deliver the clear before invoking the reset service.
        until = time.monotonic() + .3
        while time.monotonic() < until:
            node.pump()
        if not node.reset().success:
            raise AssertionError('Healthy cleared stop could not be reset')
        begin = time.monotonic()
        node.wait_for(lambda: node.stopped('STOP_COMMAND_STALE_OR_INVALID', begin))
        node.mode = 'healthy'
        node.wait_for(node.moving)
        report['cases'].append('stop_latch_requires_clear_reset_and_new_command')

        extra = node.create_publisher(TwistStamped, '/wheeled_nav/cmd_vel_raw', node.qos)
        begin = time.monotonic()
        node.wait_for(lambda: node.stopped('STOP_COMMAND_PUBLISHER_COUNT', begin))
        node.destroy_publisher(extra)
        extra = None
        node.wait_for(node.moving)
        report['cases'].append('duplicate_candidate_publisher_stops_output')

        node.mode = 'zero'
        begin = time.monotonic()
        node.wait_for(lambda: node.stopped('READY', begin))
        node.mode = 'none'
        begin = time.monotonic()
        node.wait_for(lambda: node.stopped('STOP_COMMAND_STALE_OR_INVALID', begin))
        report['cases'].extend(['zero_command_stays_zero', 'command_loss_stops_output'])
        report['final_bridge_status'] = node.bridge_status
        report['sport_publishers'] = node.count_publishers('/api/sport/request')
        report['passed'] = True
    except Exception as exc:
        report['error'] = str(exc)
        raise
    finally:
        if extra is not None:
            node.destroy_publisher(extra)
        # Only our private test process groups are terminated. The bridge is a
        # forced dry run throughout, so cleanup cannot open or write USB.
        for process in processes:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in processes:
            try:
                process.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=2.)
        for logfile in logfiles:
            logfile.close()
        node.destroy_node()
        rclpy.shutdown()
        report['elapsed_seconds'] = round(55. - max(0., deadline - time.monotonic()), 3)
        (args.output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
