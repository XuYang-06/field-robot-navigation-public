#!/usr/bin/env python3
"""Read-only evidence of same-goal recovery in an existing private FAR simulation.

No goals, poses, reset requests or velocity commands are published. Run before
replacing the local planner to preserve the original FAR graph and user scene.
"""
import argparse
import hashlib
import json
import math
import os
import time
from pathlib import Path

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from unitree_api.msg import Request


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--snapshot', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--planner', type=Path, required=True)
    parser.add_argument('--far-pid', type=int, required=True)
    parser.add_argument('--duration', type=float, default=90.)
    args = parser.parse_args()
    if (os.environ.get('ROS_LOCALHOST_ONLY') != '1' or
            os.environ.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp' or
            not 166 <= int(os.environ.get('ROS_DOMAIN_ID', '-1')) <= 199):
        raise RuntimeError('Requires a private localhost FastDDS simulation')
    baseline = json.loads(args.snapshot.read_text())
    identity = next(token for token in baseline['far']['data'].split()
                    if token.startswith('goal_stamp_ns='))
    goal = baseline['route']['poses'][-1]['pose']['position']
    goal_xy = [goal['x'], goal['y']]
    obstacles = json.loads(baseline['obstacles']['data'])
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('readonly_far_stall_resume_observer')
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    state, samples, commands, events = {}, [], [], []
    start = time.monotonic()
    subscriptions = []
    def status(key, msg):
        if state.get(key) != msg.data:
            events.append(dict(t=time.monotonic()-start, topic=key, value=msg.data))
        state[key] = msg.data
    for key, topic, qos in (
            ('far', '/far_planner/status', retained),
            ('obstacles', '/simulation/obstacles/status', retained),
            ('planner', '/go2_ground_nav/status', 10),
            ('control', '/go2_ground_nav/control_status', 10),
            ('gate', '/go2_ground_nav/gate_status', 10)):
        subscriptions.append(node.create_subscription(String, topic,
            lambda msg, key=key: status(key, msg), qos))
    def odom(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        pose = [p.x-.22*math.cos(yaw), p.y-.22*math.sin(yaw), yaw]
        samples.append([time.monotonic()-start, *pose])
        state['body'] = pose
    def sport(msg):
        if msg.header.identity.api_id == 1008:
            value = json.loads(msg.parameter)
            commands.append([time.monotonic()-start, value['x'], value['y'], value['z']])
        elif msg.header.identity.api_id == 1003:
            # The actual gate sends StopMove, not Move(0,0,0), on arrival.
            commands.append([time.monotonic()-start, 0., 0., 0.])
    subscriptions.append(node.create_subscription(Odometry, '/state_estimation', odom, qos_profile_sensor_data))
    subscriptions.append(node.create_subscription(Request, '/simulation_only/sport_request', sport, 10))
    report = dict(passed=False, scope='original live FAR graph and same user goal; read-only observer',
                  goal_identity=identity, goal_xy=goal_xy, far_pid=args.far_pid,
                  planner_sha256=hashlib.sha256(args.planner.read_bytes()).hexdigest())
    reached_at = None
    try:
        while time.monotonic()-start < args.duration:
            rclpy.spin_once(node, timeout_sec=.05)
            if node.count_publishers('/api/sport/request'):
                raise RuntimeError('Unexpected real Sport publisher')
            if not Path('/proc/%d' % args.far_pid).exists():
                raise RuntimeError('Original FAR process exited')
            if 'obstacles' in state:
                current = json.loads(state['obstacles'])
                if current['objects'] != obstacles['objects'] or current['revision'] != obstacles['revision']:
                    raise RuntimeError('User obstacle scene changed during observation')
            far = state.get('far', '')
            if 'goal_stamp_ns=' in far and identity not in far.split():
                raise RuntimeError('Active goal changed during observation')
            if far.startswith('GOAL_REACHED') and identity in far.split():
                reached_at = reached_at or time.monotonic()
            if reached_at and time.monotonic()-reached_at > 1.2:
                break
        final = state.get('body', baseline['body_pose'])
        displacement = math.dist(final[:2], baseline['body_pose'][:2])
        error = math.dist(final[:2], goal_xy)
        travel = sum(math.dist(a[1:3], b[1:3]) for a, b in zip(samples, samples[1:]))
        stopped = bool(commands) and all(abs(v) < 1e-5 for row in commands[-5:] for v in row[1:])
        clearance = min((math.hypot(max(abs(row[1]-box['x'])-box['size_x']/2, 0),
                                   max(abs(row[2]-box['y'])-box['size_y']/2, 0))
                         for row in samples for box in obstacles['objects']), default=None)
        report.update(reached=bool(reached_at), stopped=stopped, final_pose=final,
                      goal_error_m=error, net_displacement_m=displacement, travel_m=travel,
                      elapsed_wall_s=time.monotonic()-start,
                      min_center_to_inserted_boxes_m=clearance,
                      nonzero_fake_sport_commands=sum(any(abs(v)>.001 for v in row[1:]) for row in commands),
                      final_statuses=state,
                      passed=bool(reached_at) and stopped and error < .35 and displacement > .3)
    except Exception as error:
        report['error'] = str(error)
    finally:
        report['real_sport_publishers'] = node.count_publishers('/api/sport/request')
        (args.output/'report.json').write_text(json.dumps(report, indent=2))
        (args.output/'observation.json').write_text(json.dumps(dict(samples=samples, commands=commands, events=events)))
        print(json.dumps(report, indent=2), flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
