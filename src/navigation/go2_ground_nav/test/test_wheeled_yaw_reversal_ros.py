#!/usr/bin/env python3
"""Exercise wheel reversal through the real planner's unsafe-straight fallback.

Only localhost ROS_DOMAIN_ID 220/221 is allowed. This starts one planner with
explicit synthetic wheel parameters; it starts no FAR, gate, driver or USB.
The robot pose stays fixed and applied feedback stays zero. Published planner
commands, control reasons and canonical obstacle points are the test evidence.
"""
import argparse
import json
import math
import os
from pathlib import Path
import time
import traceback

from test_unified_fixture import Fixture, Processes, effective_profile, rclpy, require_isolation


def dense(vertices, spacing=.05):
    points = []
    for a, b in zip(vertices, vertices[1:]):
        count = max(1, int(math.ceil(math.hypot(b[0]-a[0], b[1]-a[1])/spacing)))
        points.extend((a[0]+i*(b[0]-a[0])/count, a[1]+i*(b[1]-a[1])/count)
                      for i in range(count))
    return points + [vertices[-1]]


def segment_distance(point, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    length2 = dx*dx+dy*dy
    fraction = max(0., min(1., ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/length2)) \
        if length2 else 0.
    return math.hypot(point[0]-a[0]-fraction*dx, point[1]-a[1]-fraction*dy)


def sweep_clearance(v, w, point):
    """Independent continuous point-to-segment check over the 1.2 s sweep."""
    x = y = yaw = 0.
    minimum = math.hypot(*point)
    for unused in range(12):
        next_yaw = yaw+w*.1
        if abs(w) < 1e-9:
            nx, ny = x+v*.1*math.cos(yaw), y+v*.1*math.sin(yaw)
        else:
            nx = x+v/w*(math.sin(next_yaw)-math.sin(yaw))
            ny = y+v/w*(math.cos(yaw)-math.cos(next_yaw))
        minimum = min(minimum, segment_distance(point, (x, y), (nx, ny)))
        x, y, yaw = nx, ny, next_yaw
    return minimum


def run(args):
    require_isolation()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    if (output / 'go2_grid_planner.log').exists():
        raise RuntimeError('Use a fresh output directory for this regression')
    nodes = effective_profile(args.source_root.resolve(), args.launch_entry)
    parameters = dict(nodes['go2_grid_planner']['parameters'])
    parameters.update({
        'robot.platform': 'wheeled',
        'robot.sensor_offset_x': .22,  # Fixture publishes this sensor offset.
        'robot.sensor_offset_y': 0.,
        'grid.inflation_radius': .30,
        'control.max_speed': .20,
        'control.max_yaw_rate': .30,
        'control.max_linear_acceleration': .25,
        'control.max_yaw_acceleration': .50,
        'control.allow_reverse': False,
        'unified_route.minimum_speed': 0.,
        'unified_route.minimum_yaw_rate': 0.,
        'raw.turning_use_planning_radius': True,
        'local_priority.lidar_translation': [0., 0., 0.],
        'local_priority.lidar_rotation': [1., 0., 0., 0., 1., 0., 0., 0., 1.],
    })
    processes, fixture = Processes(output), None
    report = {
        'passed': False, 'cases': [], 'domain': int(os.environ['ROS_DOMAIN_ID']),
        'localhost_only': True, 'real_robot_used': False, 'real_gate_started': False,
        'sport_messages_published': False, 'odometry_integration': False,
        'applied_feedback_zero': True, 'explicit_test_parameters': parameters,
    }
    started = time.monotonic()
    rclpy.init()

    def record(case, **details):
        value = {'case': case, 'passed': True, **details}
        report['cases'].append(value)
        print(json.dumps(value), flush=True)

    try:
        processes.start('go2_grid_planner', args.planner,
                        nodes['go2_grid_planner'], parameters=parameters)
        fixture = Fixture(processes, parameters)
        fixture.spin(1.3)
        goal, heading = (3., 0.), .30
        nominal_v = .20*math.cos(heading)
        nominal_w = 2.*math.sin(heading)/.60*nominal_v
        for old_sign in (1., -1.):
            label = 'positive_to_negative' if old_sign > 0 else 'negative_to_positive'
            obstacle = (.43, old_sign*.20)
            new_corner = (1.2, -old_sign*1.2*math.tan(heading))
            old_corner = (1.2, old_sign*1.2*math.tan(heading))
            route_before = dense([(0., 0.), old_corner, goal])
            route_after = dense([(0., 0.), new_corner, goal])
            route_clearance = min(segment_distance(obstacle, a, b)
                                  for a, b in zip(route_after, route_after[1:]))
            straight_clearance = sweep_clearance(nominal_v, 0., obstacle)
            new_arc_clearance = sweep_clearance(nominal_v, -old_sign*nominal_w, obstacle)
            fixture.require(route_clearance > .31 and
                            math.hypot(*obstacle) > .45 and
                            straight_clearance < .29 and new_arc_clearance > .30,
                            'Fixture geometry does not isolate unsafe straight/safe new arc')
            fixture.raw_box = fixture.live_box = None
            fixture.reset()
            fixture.synthetic_route(route_before)
            fixture.next['raw'] = fixture.next['map'] = 0.
            baseline = fixture.phase(label+'_baseline')

            def established():
                commands = fixture.samples('commands', baseline+.5)
                return len(commands) >= 3 and all(
                    sample['v'] > .18 and old_sign*sample['w'] > .17
                    for sample in commands[-3:])

            fixture.wait(established, 6., 'Did not establish previous signed tracking command')
            previous_command = dict(fixture.received['commands'][-1])
            # Send the new route and both observations immediately after a
            # control sample. Any old-route collision race is rejected below,
            # rather than incorrectly credited as reversal branch coverage.
            since = fixture.phase(label+'_reversal_and_obstacle')
            fixture.synthetic_route(route_after)
            fixture.raw_box = fixture.live_box = (
                obstacle[0], obstacle[0], obstacle[1], obstacle[1])
            fixture.next['raw'] = fixture.next['map'] = fixture.next['route'] = 0.
            fixture.wait(lambda: any(old_sign*sample['w'] < -.015
                                     for sample in fixture.samples('commands', since)),
                         4., 'New turn direction never resumed')
            samples = fixture.samples('commands', since)
            first_opposite_index = next(i for i, sample in enumerate(samples)
                                        if old_sign*sample['w'] < -.015)
            before_opposite = samples[:first_opposite_index]
            zeros = [sample for sample in before_opposite
                     if abs(sample['v']) < 1e-8 and abs(sample['w']) < 1e-8]
            fixture.require(bool(zeros), 'Opposite yaw was published before a double-zero sample')
            first_zero = zeros[0]
            reasons = fixture.samples('control', since)
            accepted_reasons = {'STOP_UNIFIED_ARC_UNSAFE', 'UNIFIED_BRAKE_TURN_REVERSAL'}
            matching = [reason for reason in reasons
                        if reason['value'] in accepted_reasons and
                        abs(reason['at']-first_zero['at']) <= .16]
            fixture.require(bool(matching),
                            'Zero came from another stop, not unsafe-straight reversal coverage')
            invalid_reasons = [reason for reason in reasons
                               if reason['at'] <= samples[first_opposite_index]['at']+.02 and
                               (reason['value'].startswith('WAIT') or
                                reason['value'].startswith('STOP')) and
                               reason['value'] not in accepted_reasons]
            fixture.require(not invalid_reasons,
                            'Input/old-route stop confounded the reversal test: '+repr(invalid_reasons))
            first_opposite = samples[first_opposite_index]
            fixture.require(abs(first_opposite['w']) <= .050001,
                            'Opposite yaw skipped its first acceleration step')
            fixture.require(any(sample['v'] > .18 and old_sign*sample['w'] > .17
                                for sample in [previous_command]+before_opposite),
                            'No signed previous motion immediately before the braking sample')
            fixture.wait(lambda: any(sample['v'] > .17 and old_sign*sample['w'] < -.16
                                     for sample in fixture.samples('commands', first_opposite['at'])),
                         5., 'Safe opposite curved tracking did not recover')
            fixture.spin(.25)
            after_brake = fixture.samples('commands', first_zero['at'])
            clearances = [sweep_clearance(sample['v'], sample['w'], obstacle)
                          for sample in after_brake]
            fixture.require(all(value >= .30-1e-6 for value in clearances),
                            'A published command breached continuous obstacle clearance')
            canonical = fixture.samples('canonical', since)
            fixture.require(any(sample['height'] == 1 and any(
                math.hypot(point[0]-obstacle[0], point[1]-obstacle[1]) < .01
                for point in sample['points']) for sample in canonical),
                'No evidence that the planner retained the injected obstacle')
            fixture.require(not any('NO_TASK_PROGRESS' in reason['value'] or
                                    'NO_RESPONSE' in reason['value'] for reason in reasons),
                            'Braking acquired a spurious turn-progress failure')
            record(label, obstacle=obstacle, same_goal=goal,
                   previous_command=previous_command, first_zero=first_zero,
                   first_opposite=first_opposite, brake_reasons=matching,
                   route_clearance_m=route_clearance,
                   rejected_straight_clearance_m=straight_clearance,
                   new_steady_arc_clearance_m=new_arc_clearance,
                   minimum_published_sweep_clearance_m=min(clearances),
                   commands_after_brake=len(after_brake))
        report['passed'] = True
    except Exception:
        report['failure'] = traceback.format_exc()
        print(report['failure'], flush=True)
    finally:
        report['elapsed_sec'] = time.monotonic()-started
        report['launched'] = processes.records
        if fixture is not None:
            report['observations'] = fixture.received
            report['last_state'] = fixture.state
        processes.close()
        if fixture is not None:
            fixture.close()
        rclpy.shutdown()
        (output / 'report.json').write_text(json.dumps(report, indent=2)+'\n')
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-root', type=Path, required=True)
    parser.add_argument('--planner', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--launch-entry', default='system_real_robot_pcd_far_navigation_unified.launch.py')
    raise SystemExit(run(parser.parse_args()))
