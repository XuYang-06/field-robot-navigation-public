#!/usr/bin/env python3
"""Shared private-domain test machinery; never launches a real launch service.

The production launch is *constructed* to recover its exact effective node
parameters. Only three explicitly allow-listed executables can be spawned.
No Go2 SDK, sensor driver, localization process, or Sport publisher is used.
"""
import hashlib
from array import array
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import time
from unittest.mock import patch


def require_isolation():
    if os.environ.get('ROS_DOMAIN_ID') not in ('220', '221'):
        raise RuntimeError('Set ROS_DOMAIN_ID=220 or 221 before starting this fixture')
    for name, expected in (('ROS_LOCALHOST_ONLY', '1'), ('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')):
        if os.environ.get(name) != expected:
            raise RuntimeError('Fixture requires %s=%s' % (name, expected))
    for name in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE'):
        if os.environ.get(name):
            raise RuntimeError('Remove custom DDS profile: ' + name)


require_isolation()

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Empty, Header, String


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    if spec is None or spec.loader is None:
        raise RuntimeError('Cannot load ' + str(path))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def effective_profile(source_root, launch_entry):
    from launch.actions import ExecuteProcess
    from launch_ros.actions import Node
    inspection = load_module('unified_launch_inspector', source_root /
        'src/navigation/go2_ground_nav/test/test_local_priority_launch_parameters.py')
    entry = load_module('unified_launch_under_test', source_root /
        'src/bringup/vehicle_simulator/launch' / launch_entry)
    forbidden = AssertionError('Launch inspection may not execute a node or process')
    with patch.object(Node, 'execute', side_effect=forbidden), \
            patch.object(ExecuteProcess, 'execute', side_effect=forbidden):
        nodes, _ = inspection.inspect_description(entry.generate_launch_description(), {
            'start_rviz': 'false', 'enable_motion': 'false',
            'pcd_path': str(source_root / 'maps/clean_with_route.pcd')})
    planner = nodes['go2_grid_planner']['parameters']
    expected = {'global_route.lookahead': 1.2, 'control.lookahead': .6,
                'control.max_speed': .8, 'control.max_yaw_rate': 1.,
                'grid.inflation_radius': .25, 'raw.obstacle_hold_seconds': .35,
                'robot.sensor_offset_x': .22, 'unified_route.minimum_speed': .15,
                'unified_route.minimum_yaw_rate': .15}
    for key, value in expected.items():
        if key not in planner or not math.isclose(float(planner[key]), value, abs_tol=1e-10):
            raise AssertionError('Real parameter profile mismatch %s: %r, expected %r' %
                                 (key, planner.get(key), value))
    if not planner.get('unified_route.enabled', False):
        raise AssertionError('Candidate launch did not enable unified_route.enabled')
    if nodes['go2_sport_command_gate']['parameters']['enable_motion']:
        raise AssertionError('Inspection must keep real motion disabled')
    return nodes


def cloud(frame, points, stamp, raw=False):
    names = ('x', 'y', 'z', 'intensity', 'time') if raw else ('x', 'y', 'z', 'intensity')
    values = [tuple(point) + (0.,) for point in points] if raw else points
    return PointCloud2(header=Header(frame_id=frame, stamp=stamp), height=1, width=len(points),
        fields=[PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                for i, name in enumerate(names)], is_bigendian=False, point_step=4*len(names),
        row_step=4*len(names)*len(points), is_dense=True,
        data=array('B', np.asarray(values, dtype='<f4').reshape((-1, len(names))).tobytes()))


def decode_cloud(message):
    fields = {field.name: field.offset for field in message.fields}
    if any(name not in fields for name in ('x', 'y', 'z', 'intensity')):
        raise AssertionError('Expected canonical xyzi PointCloud2')
    if not message.height or not message.width:
        return []
    names = ('x', 'y', 'z', 'intensity')
    dtype = np.dtype({'names': names, 'formats': ['<f4']*4,
                      'offsets': [fields[name] for name in names],
                      'itemsize': message.point_step})
    data = np.ndarray((message.height, message.width), dtype=dtype,
                      buffer=message.data, strides=(message.row_step, message.point_step))
    return np.column_stack([data[name].ravel() for name in names]).tolist()


def polyline_distance(point, line):
    best = float('inf')
    for a, b in zip(line, line[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        den = dx*dx+dy*dy
        part = max(0., min(1., ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/den)) if den else 0.
        best = min(best, math.hypot(point[0]-a[0]-part*dx, point[1]-a[1]-part*dy))
    return best


def sampled_route(line, step=.025):
    for a, b in zip(line, line[1:]):
        count = max(1, int(math.ceil(math.hypot(b[0]-a[0], b[1]-a[1])/step)))
        for i in range(count+1):
            t = i/count
            yield a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])


def box_distance(point, bounds):
    x0, x1, y0, y1 = bounds
    return math.hypot(max(x0-point[0], 0., point[0]-x1),
                      max(y0-point[1], 0., point[1]-y1))


def route_box_distance(line, bounds):
    """Exact 2D segment/rectangle clearance, including segment interiors."""
    x0, x1, y0, y1 = bounds
    answer = float('inf')
    for a, b in zip(line, line[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        low, high = 0., 1.
        intersects = True
        for start, delta, minimum, maximum in ((a[0], dx, x0, x1), (a[1], dy, y0, y1)):
            if abs(delta) < 1e-15:
                if start < minimum or start > maximum: intersects = False
                continue
            first, last = (minimum-start)/delta, (maximum-start)/delta
            low, high = max(low, min(first, last)), min(high, max(first, last))
        if intersects and low <= high:
            return 0.
        answer = min(answer, box_distance(a, bounds), box_distance(b, bounds))
        denominator = dx*dx+dy*dy
        for x, y in ((x0,y0), (x0,y1), (x1,y0), (x1,y1)):
            t = max(0., min(1., ((x-a[0])*dx+(y-a[1])*dy)/denominator)) if denominator else 0.
            answer = min(answer, math.hypot(x-a[0]-t*dx, y-a[1]-t*dy))
    return answer


def box_returns(bounds):
    x0, x1, y0, y1 = bounds
    values = []
    for x in np.arange(x0, x1+.0001, .04):
        for y in (y0, y1):
            for z in (.35, .45, .55, .65):
                values.append((float(x), float(y), z, z))
    for y in np.arange(y0, y1+.0001, .04):
        for x in (x0, x1):
            for z in (.35, .45, .55, .65):
                values.append((float(x), float(y), z, z))
    return values


class Processes:
    def __init__(self, output):
        self.output, self.processes, self.logs, self.records = output, {}, {}, {}

    def start(self, name, executable, definition, parameters=None):
        if name not in ('go2_grid_planner', 'far_planner', 'pcd_far_real_bridge'):
            raise AssertionError('Executable is outside fixture allow list: '+name)
        executable = Path(executable).resolve()
        if not executable.is_file():
            raise RuntimeError('Missing tested executable: '+str(executable))
        parameter_file = self.output / (name+'_parameters.yaml')
        values = parameters if parameters is not None else definition['parameters']
        parameter_file.write_text(yaml.safe_dump({name: {'ros__parameters': values}}))
        command = ([os.sys.executable, str(executable)] if executable.suffix == '.py' else
                   [str(executable)]) + ['--ros-args', '-r', '__node:='+name,
                                        '--params-file', str(parameter_file)]
        for source, target in definition.get('remaps', {}).items():
            command += ['-r', source+':='+target]
        log = (self.output / (name+'.log')).open('a')
        self.logs[name] = log
        self.processes[name] = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True, env=dict(os.environ, ROS_LOG_DIR=str(self.output/'ros_logs')))
        self.records[name] = {'command': command, 'sha256': hashlib.sha256(executable.read_bytes()).hexdigest(),
                              'effective_parameters': values}

    def check(self):
        for name, process in self.processes.items():
            if process.poll() is not None:
                raise AssertionError(name+' exited; inspect its log')

    def stop(self, name):
        process = self.processes.pop(name, None)
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try: process.wait(timeout=4.)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                try: process.wait(timeout=2.)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=2.)
        log = self.logs.pop(name, None)
        if log is not None: log.close()

    def close(self):
        for name in list(self.processes): self.stop(name)


class Fixture:
    def __init__(self, processes, parameters):
        self.processes, self.parameters = processes, parameters
        self.lidar_inverse = np.linalg.inv(np.asarray(parameters['local_priority.lidar_rotation']).reshape(3, 3))
        self.lidar_translation = np.asarray(parameters['local_priority.lidar_translation'])
        self.node = rclpy.create_node('unified_route_private_fixture')
        self.retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.reliable = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self.started, self.phase_name, self.phase_started = time.monotonic(), 'startup', time.monotonic()
        self.state = {'x': 0., 'y': 0., 'yaw': 0., 'v': 0., 'w': 0., 'command_time': 0.}
        self.integrate = False
        self.actuator_deadband = 0.
        self.odom_source_delay = 0.
        self.enabled = {'odom': True, 'raw': True, 'live': True, 'static': True, 'ready': True}
        self.source_age = 0.
        self.raw_box = None
        self.live_box = None
        self.sensor_points = None
        self.route_points = None
        self.route_enabled = True
        self.last_route_message = None
        self.route_wobble = False
        self.empty_route = False
        self.feedback_enabled = True
        self.feedback_zero = True
        self.feedback_delay = 0.
        self.last_grid = None
        self.received = {name: [] for name in ('commands', 'control', 'status', 'far_status',
                                              'click_status', 'scene_status', 'far_paths', 'paths',
                                              'snapshots', 'canonical')}
        self.pub = {
            'odom': self.node.create_publisher(Odometry, '/state_estimation', self.reliable),
            'raw': self.node.create_publisher(PointCloud2, '/utlidar/transformed_cloud', self.reliable),
            'live': self.node.create_publisher(PointCloud2, '/terrain_map', self.reliable),
            'scan': self.node.create_publisher(PointCloud2, '/registered_scan', self.reliable),
            'static': self.node.create_publisher(PointCloud2, '/far_pcd_terrain_adapter/terrain_cloud', self.retained),
            'static_local': self.node.create_publisher(PointCloud2, parameters['global_route.static_terrain_topic'], self.retained),
            'candidates': self.node.create_publisher(PointCloud2, '/far_pcd_terrain_adapter/surface_candidates_debug', self.retained),
            'ready': self.node.create_publisher(Bool, '/localization_ready', 10),
            'click': self.node.create_publisher(PointStamped, '/go2_ground_nav/clicked_goal', 10),
            'reset': self.node.create_publisher(Empty, '/go2_ground_nav/reset_navigation', 10),
            'gated': self.node.create_publisher(TwistStamped, '/go2_ground_nav/cmd_vel_gated', 20),
        }
        self.route_pub = None
        self.subscriptions = []
        self.subscriptions.append(self.node.create_subscription(OccupancyGrid,
            '/go2_ground_nav/grid', self.on_grid, 1))
        self.subscriptions.append(self.node.create_subscription(TwistStamped,
            '/go2_ground_nav/cmd_vel_raw', self.on_command, 20))
        for name, topic, qos in (
            ('control', '/go2_ground_nav/control_status', 20), ('status', '/go2_ground_nav/status', 20),
            ('far_status', '/far_planner/status', self.retained),
            ('click_status', '/go2_ground_nav/goal_click_status', self.retained),
            ('scene_status', '/far_real/scene_status', self.retained)):
            self.subscriptions.append(self.node.create_subscription(String, topic,
                lambda msg, name=name: self.append(name, value=msg.data), qos))
        for name, topic, qos in (('far_paths', '/far_planner/global_path', self.retained),
                                ('paths', '/go2_ground_nav/path', 20)):
            self.subscriptions.append(self.node.create_subscription(NavPath, topic,
                lambda msg, name=name: self.append(name,
                    source_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9, points=[
                    [pose.pose.position.x, pose.pose.position.y] for pose in msg.poses]), qos))
        for name, topic in (('snapshots', '/far_real/terrain_snapshot'),
                            ('canonical', '/go2_ground_nav/shared_obstacles')):
            self.subscriptions.append(self.node.create_subscription(PointCloud2, topic,
                lambda msg, name=name: self.on_cloud(name, msg), 20))
        self.ground = [(i*.075, j*.075, 0., 0.) for i in range(-68, 81) for j in range(-54, 55)]
        self.next = {key: 0. for key in ('odom', 'raw', 'map', 'route', 'feedback', 'check')}
        self.previous = time.monotonic()

    def on_grid(self, message):
        self.last_grid = {'at': time.monotonic(), 'frame': message.header.frame_id,
            'width': message.info.width, 'height': message.info.height,
            'resolution': message.info.resolution,
            'origin': [message.info.origin.position.x, message.info.origin.position.y],
            'data': list(message.data)}

    def on_cloud(self, name, message):
        points = decode_cloud(message)
        # Complete static terrain can contain tens of thousands of points;
        # retain obstacle evidence and counts, never duplicate its ground
        # array in every diagnostic snapshot.
        obstacles = [point for point in points if point[3] > .1]
        self.append(name, points=obstacles, point_count=len(points),
                    ground_count=len(points)-len(obstacles), height=message.height,
                    stamp_ns=message.header.stamp.sec*1000000000+message.header.stamp.nanosec)

    def append(self, name, **kwargs):
        self.received[name].append({'at': time.monotonic(), 'phase': self.phase_name, **kwargs})

    def on_command(self, message):
        self.state.update(v=message.twist.linear.x, w=message.twist.angular.z,
                          command_time=time.monotonic())
        self.append('commands', source_stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9,
                    source_age=self.node.get_clock().now().nanoseconds*1e-9-(message.header.stamp.sec+message.header.stamp.nanosec*1e-9),
                    v=message.twist.linear.x, w=message.twist.angular.z,
                    x=self.state['x'], y=self.state['y'], yaw=self.state['yaw'])

    def synthetic_route(self, points):
        if self.route_pub is None:
            if self.node.count_publishers('/far_planner/global_path'):
                raise AssertionError('Synthetic route must never compete with running FAR')
            self.route_pub = self.node.create_publisher(NavPath, '/far_planner/global_path', self.retained)
        self.route_points = points
        self.next['route'] = 0.

    def reset(self):
        self.pub['reset'].publish(Empty())

    def click(self, x, y):
        message = PointStamped(header=Header(frame_id='map', stamp=self.node.get_clock().now().to_msg()))
        message.point.x, message.point.y = float(x), float(y)
        self.pub['click'].publish(message)

    def phase(self, name):
        self.phase_name, self.phase_started = name, time.monotonic()
        return self.phase_started

    def samples(self, name, since=None):
        return [x for x in self.received[name] if x['at'] >= (self.phase_started if since is None else since)]

    def require(self, condition, message):
        if not condition:
            raise AssertionError(message+'; state='+repr(self.state)+'; status='+
                repr(self.received['control'][-3:])+'; scene='+repr(self.received['scene_status'][-2:]))

    def tick(self):
        now = time.monotonic()
        dt, self.previous = min(.03, now-self.previous), now
        if self.integrate and now-self.state['command_time'] < .3:
            yaw, v, w = self.state['yaw'], self.state['v'], self.state['w']
            if abs(v)<self.actuator_deadband: v=0.
            if abs(w)<self.actuator_deadband: w=0.
            self.state['x'] += v*dt*math.cos(yaw+w*dt/2)
            self.state['y'] += v*dt*math.sin(yaw+w*dt/2)
            self.state['yaw'] = math.atan2(math.sin(yaw+w*dt), math.cos(yaw+w*dt))
        c, s = math.cos(self.state['yaw']), math.sin(self.state['yaw'])
        stamp = self.node.get_clock().now().to_msg()
        def odom():
            odom_stamp = (self.node.get_clock().now()-Duration(seconds=self.odom_source_delay)).to_msg() \
                if self.odom_source_delay else stamp
            message = Odometry(header=Header(frame_id='map', stamp=odom_stamp))
            message.child_frame_id = 'body'
            message.pose.pose.position.x = self.state['x']+.22*c
            message.pose.pose.position.y = self.state['y']+.22*s
            message.pose.pose.position.z = .5
            message.pose.pose.orientation.z = math.sin(self.state['yaw']/2.)
            message.pose.pose.orientation.w = math.cos(self.state['yaw']/2.)
            self.pub['odom'].publish(message)
        published_odom = False
        if now >= self.next['odom']:
            if self.enabled['odom']:
                odom(); published_odom = True
            if self.enabled['ready']: self.pub['ready'].publish(Bool(data=True))
            self.next['odom'] = now+.019
        if self.enabled['raw'] and now >= self.next['raw']:
            if self.enabled['odom'] and not published_odom: odom()
            if self.sensor_points is not None:
                points = self.sensor_points
            elif self.raw_box is None:
                points = [(2., 2., -.6, 0.)]
            else:
                points = []
                for x, y, z, intensity in box_returns(self.raw_box):
                    imu = np.asarray((c*(x-self.state['x'])+s*(y-self.state['y'])-.22,
                                      -s*(x-self.state['x'])+c*(y-self.state['y']), z-.5))
                    lidar = self.lidar_inverse.dot(imu-self.lidar_translation)
                    points.append((float(lidar[0]), float(lidar[1]), float(lidar[2]), intensity))
            self.pub['raw'].publish(cloud('body', points, stamp, raw=True))
            self.next['raw'] = now+.095
        if now >= self.next['map']:
            message = cloud('map', self.ground, stamp)
            if self.enabled['static']:
                self.pub['static'].publish(message); self.pub['static_local'].publish(message)
                self.pub['candidates'].publish(message)
            if self.enabled['live']:
                live_message=cloud('map',self.ground+box_returns(self.live_box),stamp) \
                    if self.live_box is not None else message
                self.pub['live'].publish(live_message); self.pub['scan'].publish(live_message)
            self.next['map'] = now+.19
        if self.route_enabled and self.route_pub is not None and self.route_points is not None and now >= self.next['route']:
            route = NavPath(header=Header(frame_id='map', stamp=stamp))
            for i, (x, y) in enumerate([] if self.empty_route else self.route_points):
                pose = PoseStamped(header=route.header)
                wobble = (.03 if int(now*5)%2 else -.03)*math.sin(math.pi*i/(len(self.route_points)-1)) \
                    if self.route_wobble else 0.
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = float(x), float(y+wobble), .5
                pose.pose.orientation.w = 1.
                route.poses.append(pose)
            self.route_pub.publish(route)
            self.last_route_message = route
            self.next['route'] = now+.195
        if self.feedback_enabled and now >= self.next['feedback']:
            feedback_stamp = (self.node.get_clock().now()-Duration(seconds=self.feedback_delay)).to_msg()
            message = TwistStamped(header=Header(frame_id='vehicle', stamp=feedback_stamp))
            if not self.feedback_zero:
                message.twist.linear.x, message.twist.angular.z = self.state['v'], self.state['w']
            self.pub['gated'].publish(message)
            self.next['feedback'] = now+.019
        if now >= self.next['check']:
            self.processes.check()
            self.require(self.node.count_publishers('/api/sport/request') == 0,
                         'Unexpected Sport publisher in private domain')
            self.next['check'] = now+.5
        rclpy.spin_once(self.node, timeout_sec=.003)

    def spin(self, duration):
        until = time.monotonic()+duration
        while time.monotonic() < until: self.tick()

    def wait(self, predicate, timeout, message):
        until = time.monotonic()+timeout
        while time.monotonic() < until:
            self.tick()
            if predicate(): return
        self.require(False, message)

    def zero_after(self, deadline, label):
        self.wait(lambda: len(self.samples('commands', deadline)) >= 2, 2.,
                  label+' (insufficient observed command samples)')
        values = self.samples('commands', deadline)
        self.require(len(values) >= 2 and all(abs(v['v'])+abs(v['w']) < 1e-8 for v in values), label)
        return len(values)

    def moving_after(self, since):
        return any(v['v'] > .02 for v in self.samples('commands', since))

    def close(self):
        self.node.destroy_node()
