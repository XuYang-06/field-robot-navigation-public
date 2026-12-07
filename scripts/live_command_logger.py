#!/usr/bin/env python3
"""Read-only ROS command recorder; never creates a publisher or sends robot commands."""
import argparse
import collections
import datetime
import glob
import json
import math
import os
import signal
import time


def timestamp():
    return datetime.datetime.now().astimezone().isoformat(timespec='milliseconds')


def inherit_ros_environment():
    for path in glob.glob('/proc/[0-9]*/cmdline'):
        try:
            cmd = open(path, 'rb').read()
            if b'/go2_sport_command_gate' not in cmd or b'--ros-args' not in cmd:
                continue
            for entry in open(path.replace('cmdline', 'environ'), 'rb').read().split(b'\0'):
                if b'=' not in entry:
                    continue
                key, value = entry.split(b'=', 1)
                if key.decode() in ('RMW_IMPLEMENTATION', 'CYCLONEDDS_URI', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY'):
                    os.environ[key.decode()] = value.decode()
            return path.split('/')[2]
        except (OSError, UnicodeError):
            continue
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    os.makedirs(args.output, exist_ok=True)
    gate_pid = inherit_ros_environment()
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    rclpy.init()
    node = rclpy.create_node('go2_readonly_command_logger_' + str(os.getpid()))
    qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)
    running = [True]
    def stop(*_):
        running[0] = False
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    latest = {}
    counts = collections.Counter()
    api_counts = collections.Counter()
    state_changes = {}
    last_record = {}
    subscriptions = {}
    received = 0
    events = open(os.path.join(args.output, 'events.jsonl'), 'a', buffering=1)
    human = open(os.path.join(args.output, 'live.log'), 'a', buffering=1)
    def log(message):
        line = timestamp() + ' ' + message
        human.write(line + '\n')
        print(line, flush=True)
    def write_event(topic, kind, data, msg=None):
        event = {'time': timestamp(), 'monotonic_s': time.monotonic(), 'topic': topic, 'kind': kind, 'data': data}
        if msg is not None and hasattr(msg, 'header') and hasattr(msg.header, 'stamp'):
            stamp = msg.header.stamp
            event['source_stamp_s'] = stamp.sec + stamp.nanosec * 1e-9
            if stamp.sec:
                event['source_age_s'] = time.time() - event['source_stamp_s']
        events.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + '\n')
    def callback(topic, msg):
        nonlocal received
        received += 1
        now = time.monotonic()
        counts[topic] += 1
        try:
            if 'cmd_vel' in topic:
                twist = msg.twist if hasattr(msg, 'twist') else msg
                data = {'vx': float(twist.linear.x), 'vy': float(twist.linear.y), 'wz': float(twist.angular.z)}
                kind = 'velocity_command'
            elif topic == '/api/sport/request':
                api = int(msg.header.identity.api_id)
                data = {'api_id': api, 'action': {1003: 'StopMove', 1008: 'Move'}.get(api, 'Other'), 'parameter': msg.parameter}
                try:
                    data['decoded_parameter'] = json.loads(msg.parameter) if msg.parameter else None
                except (ValueError, TypeError):
                    pass
                api_counts[str(api)] += 1
                kind = 'sport_request'
            elif topic == '/sportmodestate':
                data = {'velocity': [float(x) for x in msg.velocity], 'yaw_speed': float(msg.yaw_speed)}
                kind = 'robot_feedback'
            else:
                data = msg.data
                kind = 'status'
            latest[topic] = (now, data)
            if kind == 'robot_feedback' and now - last_record.get(topic, 0) < 0.2:
                return
            if kind == 'status':
                changed = state_changes.get(topic) != data
                if changed:
                    display = str(data)
                    if topic in ('/far_planner/status', '/localization_status'):
                        display = display.split()[0] if display else display
                    display_key = '__display__' + topic
                    if state_changes.get(display_key) != display and topic != '/go2_ground_nav/status':
                        log('STATE ' + topic + ' ' + display)
                        state_changes[display_key] = display
                    state_changes[topic] = data
                elif now - last_record.get(topic, 0) < 1.0:
                    return
            write_event(topic, kind, data, msg)
            last_record[topic] = now
        except Exception as exc:
            log('DECODE_ERROR ' + topic + ' ' + repr(exc))
    wanted = {'/api/sport/request', '/sportmodestate', '/localization_ready', '/localization_status', '/go2_ground_nav/control_status', '/go2_ground_nav/gate_status', '/go2_ground_nav/status', '/far_planner/status', '/go2_ground_nav/cmd_vel_raw', '/go2_ground_nav/cmd_vel_gated', '/cmd_vel_raw', '/cmd_vel_gated'}
    def discover():
        for topic, types in node.get_topic_names_and_types():
            if topic not in wanted or topic in subscriptions:
                continue
            subscriptions[topic] = node.create_subscription(get_message(types[0]), topic, lambda msg, topic=topic: callback(topic, msg), qos)
            log('SUBSCRIBE ' + topic + ' ' + types[0])
    def formatted_velocity(suffix):
        matches = [key for key in latest if key.endswith(suffix)]
        if not matches:
            return 'NO_DATA'
        topic = max(matches, key=lambda key: latest[key][0])
        when, value = latest[topic]
        return 'vx={vx:+.3f},vy={vy:+.3f},wz={wz:+.3f},age={age:.2f}s'.format(age=time.monotonic()-when, **value)
    def status(topic):
        if topic not in latest:
            return 'NO_DATA'
        when, value = latest[topic]
        return str(value) + '(age=%.2fs)' % (time.monotonic()-when)
    log('START read_only=True pid=%s gate_pid=%s output=%s' % (os.getpid(), gate_pid, args.output))
    log('Units: vx/vy=m/s, wz=rad/s. events.jsonl records every received velocity/request; feedback capped at 5 Hz. Missing data is NO_DATA, not zero. API counts are per summary interval.')
    write_event('__logger__', 'start', {'pid': os.getpid(), 'gate_pid': gate_pid, 'read_only': True})
    last_summary = time.monotonic()
    last_discovery = 0
    try:
        while running[0] and rclpy.ok():
            now = time.monotonic()
            if now-last_discovery >= 2:
                discover()
                last_discovery = now
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic()-last_summary >= 1:
                feedback = latest.get('/sportmodestate')
                actual = 'NO_DATA' if feedback is None else 'vx=%.3f,vy=%.3f,wz=%.3f,age=%.2fs' % (feedback[1]['velocity'][0], feedback[1]['velocity'][1], feedback[1]['yaw_speed'], time.monotonic()-feedback[0])
                log('RAW[' + formatted_velocity('cmd_vel_raw') + '] GATED[' + formatted_velocity('cmd_vel_gated') + '] SDK=' + json.dumps(dict(api_counts), sort_keys=True) + ' ACTUAL[' + actual + '] LOC=' + status('/localization_ready') + ' CONTROL=' + status('/go2_ground_nav/control_status') + ' GATE=' + status('/go2_ground_nav/gate_status'))
                write_event('__logger__', 'interval_counts', dict(counts))
                api_counts.clear()
                counts.clear()
                events.flush()
                last_summary = time.monotonic()
    finally:
        log('STOP received=%s' % received)
        write_event('__logger__', 'stop', {'received': received})
        events.close()
        human.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
