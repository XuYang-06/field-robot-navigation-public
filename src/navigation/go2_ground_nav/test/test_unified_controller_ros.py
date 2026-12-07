#!/usr/bin/env python3
"""Controller regression with real profile and explicit ordered FAR polylines.

Uses ideal synthetic motion exclusively in localhost domain 220/221. FAR is
not started in this fixture: hand-authored routes isolate follower behavior.
Use test_unified_far_pipeline_ros.py to validate the actual FAR/bridge chain.
"""
import argparse
import json
import math
from pathlib import Path
import time
import traceback

from test_unified_fixture import (Fixture, Processes, effective_profile, polyline_distance,
                                  rclpy, require_isolation)


def dense(points, spacing=.08):
    result = []
    for a, b in zip(points, points[1:]):
        count = max(1, int(math.ceil(math.hypot(b[0]-a[0], b[1]-a[1])/spacing)))
        result += [(a[0]+i/count*(b[0]-a[0]), a[1]+i/count*(b[1]-a[1])) for i in range(count)]
    return result+[points[-1]]


def run(args):
    require_isolation()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    nodes = effective_profile(args.source_root.resolve(), args.launch_entry)
    processes, fixture = Processes(output), None
    report = {'passed': False, 'cases': [], 'source_root': str(args.source_root.resolve()),
              'domain': int(__import__('os').environ['ROS_DOMAIN_ID']), 'localhost_only': True,
              'real_gate_started': False, 'real_robot_used': False,
              'kinematic_simulation': True, 'sport_messages_published': False}
    rclpy.init()
    started = time.monotonic()

    def record(case, **values):
        result = {'case': case, 'passed': True, **values}
        report['cases'].append(result)
        print(json.dumps({key: value for key, value in result.items()
                          if key not in ('trajectory', 'route_points')}), flush=True)

    try:
        processes.start('go2_grid_planner', args.planner, nodes['go2_grid_planner'])
        fixture = Fixture(processes, nodes['go2_grid_planner']['parameters'])
        fixture.spin(1.3)
        fixture.synthetic_route(dense([(0., 0.), (3., 0.)]))
        fixture.wait(lambda: fixture.moving_after(fixture.phase_started), 4.,
                     'Unified follower failed to produce clear forward motion')
        since = fixture.phase('same_goal_small_guidance_updates')
        fixture.route_wobble = True
        fixture.spin(2.)
        values = fixture.samples('commands', since+.3)
        fixture.require(len(values) >= 10 and all(v['v'] > .01 for v in values),
                        'Small same-goal route updates interrupted clear forward tracking')
        fixture.require(not any('STOP_NO_FRESH_PATH' in v['value'] for v in fixture.samples('control')),
                        'Same-goal updates revoked valid route')
        record('same_goal_route_updates', command_samples=len(values), guidance_hz=5.)
        fixture.route_wobble = False

        # A deliberate blocked route proves the follower cannot manufacture a
        # second route even though supported ground exists on both sides.
        since = fixture.phase('blocked_ordered_far_route')
        fixture.raw_box = (.95, 1.35, -.3, .3)
        fixture.next['raw'] = 0.
        fixture.spin(1.2)
        fixture.zero_after(since+.3, 'Blocked fixed FAR route did not stop both axes')
        paths = [x for x in fixture.samples('paths', since+.3) if x['points']]
        fixture.require(all(max(abs(p[1]) for p in x['points']) < .051 for x in paths),
                        'Follower invented a local detour around a blocked FAR route')
        fixture.require(any('UNIFIED_ROUTE_BLOCKED' in x['value'] for x in
                            fixture.samples('control')+fixture.samples('status')),
                        'Blocked FAR route did not report unified route block')
        record('no_independent_local_astar', route_y_m=0., zero_deadline_s=.3,
               occupied_route_poses_not_replaced=len(paths))
        fixture.raw_box = None
        fixture.next['raw'] = 0.
        recovered = fixture.phase('clear_ordered_route')
        fixture.wait(lambda: fixture.moving_after(recovered), 4.,
                     'Follower failed to resume ordered route after shared obstacle expired')

        old_route = fixture.last_route_message
        fixture.require(old_route is not None and old_route.poses, 'Missing old route for replay case')
        since = fixture.phase('empty_route_cancels')
        fixture.empty_route = True
        fixture.next['route'] = 0.
        fixture.spin(.5)
        fixture.zero_after(since+.23, 'Explicit empty route retained motion')
        record('empty_far_route_cancels', zero_deadline_s=.23)
        fixture.route_enabled = False
        replayed = fixture.phase('older_route_after_cancel')
        replay_age = fixture.node.get_clock().now().nanoseconds*1e-9-(
            old_route.header.stamp.sec+old_route.header.stamp.nanosec*1e-9)
        fixture.require(replay_age < float(fixture.parameters['global_route.max_age']),
                        'Replay fixture route already expired; timestamp fence was not tested')
        for unused in range(3):
            fixture.route_pub.publish(old_route)
            fixture.spin(.08)
        fixture.spin(.15)
        fixture.zero_after(replayed+.1, 'Older queued route resurrected a cancelled task')
        record('cancel_fences_queued_route', replays=3, first_replay_source_age_s=replay_age,
               replay_source_stamp_ns=old_route.header.stamp.sec*1000000000+old_route.header.stamp.nanosec)
        fixture.route_enabled = True
        fixture.empty_route = False
        fixture.next['route'] = 0.
        fixture.spin(.8)
        before_reset_route = fixture.last_route_message
        fixture.route_enabled = False
        since = fixture.phase('reset_fences_queued_route')
        fixture.reset()
        fixture.spin(.15)
        reset_replay_age = fixture.node.get_clock().now().nanoseconds*1e-9-(
            before_reset_route.header.stamp.sec+before_reset_route.header.stamp.nanosec*1e-9)
        fixture.require(reset_replay_age < float(fixture.parameters['global_route.max_age']),
                        'Pre-reset route already stale; reset fence was not exercised')
        for unused in range(3):
            fixture.route_pub.publish(before_reset_route)
            fixture.spin(.08)
        fixture.spin(.15)
        fixture.zero_after(since+.13, 'Pre-reset in-flight route resurrected cleared navigation')
        record('reset_fences_queued_route', replays=3, first_replay_source_age_s=reset_replay_age)
        fixture.route_enabled = True
        fixture.next['route'] = 0.
        fixture.spin(.5)

        # A fresh task behind the robot exercises the +/- pi heading boundary.
        # Applied gate feedback remains zero during the initial 2.6s pause,
        # exactly the condition that caused the deployed watchdog regression.
        fixture.reset()
        fixture.synthetic_route(dense([(0., 0.), (-3., 0.)]))
        fixture.route_wobble = True
        fixture.integrate = False
        fixture.feedback_zero = True
        since = fixture.phase('behind_goal_zero_applied_pause')
        fixture.spin(2.6)
        turning = [x for x in fixture.samples('commands', since+.25) if abs(x['w']) > .03]
        fixture.require(len(turning) >= 6, 'Behind goal did not produce alignment commands')
        signs = [1 if x['w'] > 0. else -1 for x in turning]
        fixture.require(len(set(signs)) == 1,
                        'Same rear goal changed turning side across +/- pi route noise')
        fixture.require(not any('NO_TASK_PROGRESS' in x['value'] or 'NO_PROGRESS' in x['value']
                                for x in fixture.samples('control')),
                        'Zero applied feedback incorrectly consumed turning timeout')
        record('rear_goal_direction_and_pause', paused_seconds=2.6,
               positive_yaw_samples=signs.count(1), negative_yaw_samples=signs.count(-1))

        fixture.integrate = True
        fixture.feedback_zero = False
        since = fixture.phase('behind_goal_ideal_motion')
        fixture.spin(.45)
        fixture.require(not any('NO_TASK_PROGRESS' in x['value'] or 'NO_PROGRESS' in x['value']
                                for x in fixture.samples('control')),
                        'Only .45s applied turning falsely tripped the progress guard')
        fixture.route_wobble = False
        trajectory = []
        def arrived():
            trajectory.append(dict(fixture.state))
            return math.hypot(fixture.state['x']+3., fixture.state['y']) <= .27
        fixture.wait(arrived, 32., 'Rear goal did not complete under ideal actual applied motion')
        fixture.spin(.8)
        fixture.require(abs(fixture.state['v'])+abs(fixture.state['w']) < 1e-6,
                        'Rear goal did not stop at arrival')
        record('rear_goal_closed_loop', distance_to_goal_m=math.hypot(
            fixture.state['x']+3., fixture.state['y']), elapsed_s=time.monotonic()-since,
            trajectory=trajectory[::max(1, len(trajectory)//150)])

        # Reset the fixture by restarting ONLY the isolated controller, rather
        # than teleporting odometry through the production jump guard.
        report['first_session_observations'] = fixture.received
        processes.stop('go2_grid_planner')
        fixture.close()
        processes.start('go2_grid_planner', args.planner, nodes['go2_grid_planner'])
        fixture = Fixture(processes, nodes['go2_grid_planner']['parameters'])
        fixture.integrate = True
        fixture.feedback_zero = False
        fixture.spin(1.3)
        bend = [(0., 0.), (.8, 0.), (.8, 1.6), (2.2, 1.6)]
        fixture.synthetic_route(dense(bend))
        since = fixture.phase('ordered_right_angle_bends')
        trajectory = []
        def bend_arrived():
            p = (fixture.state['x'], fixture.state['y'])
            distance = polyline_distance(p, bend)
            trajectory.append({'x': p[0], 'y': p[1], 'distance': distance})
            fixture.require(distance <= .25, 'Follower cut across ordered FAR bends')
            return math.hypot(p[0]-2.2, p[1]-1.6) <= .27
        fixture.wait(bend_arrived, 35., 'Ordered FAR bend route failed to complete')
        fixture.spin(.7)
        fixture.require(abs(fixture.state['v'])+abs(fixture.state['w']) < 1e-6,
                        'Bent route did not stop at arrival')
        fixture.require(any(.65 <= p['x'] <= .95 and p['y'] < .25 for p in trajectory),
                        'First ordered bend was skipped')
        fixture.require(any(.65 <= p['x'] <= .95 and p['y'] > 1.35 for p in trajectory),
                        'Second ordered bend was skipped')
        record('ordered_bends_not_shortcut', max_route_distance_m=max(p['distance'] for p in trajectory),
               elapsed_s=time.monotonic()-since,
               trajectory=trajectory[::max(1, len(trajectory)//150)])
        fixture.integrate = False
        fixture.feedback_zero = True
        x, y = fixture.state['x'], fixture.state['y']
        u_route = [(x, y), (x+1.5, y), (x+1.5, y+1.5), (x, y+1.5), (x, y+.2)]
        fixture.reset()
        fixture.synthetic_route(dense(u_route))
        since = fixture.phase('u_shape_near_goal_must_follow_corners')
        fixture.spin(.9)
        fixture.require(fixture.moving_after(since+.3),
                        'U-shaped route endpoint near robot bypassed its unvisited ordered corners')
        fixture.require(not any('GOAL_REACHED' in value['value'] or 'ARRIVED' in value['value']
                                for value in fixture.samples('control', since+.3)+
                                fixture.samples('status', since+.3)),
                        'U-shaped route incorrectly completed by endpoint Euclidean distance')
        record('near_endpoint_does_not_skip_ordered_corners', endpoint_distance_m=.2,
               ordered_route_length_m=5.8)
        report['passed'] = True
    except Exception:
        report['failure'] = traceback.format_exc()
        print(report['failure'], flush=True)
    finally:
        report['elapsed_s'] = time.monotonic()-started
        report['launched'] = processes.records
        if fixture is not None:
            report['observations'] = fixture.received
            report['final_state'] = fixture.state
            report['last_grid'] = fixture.last_grid
            report['sport_publishers'] = fixture.node.count_publishers('/api/sport/request')
        processes.close()
        if fixture is not None: fixture.close()
        rclpy.shutdown()
        (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-root', type=Path, required=True)
    parser.add_argument('--planner', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--launch-entry', default='system_real_robot_pcd_far_navigation_unified.launch.py')
    raise SystemExit(run(parser.parse_args()))
