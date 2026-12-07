#!/usr/bin/env python3
"""Actual unified controller -> shared raw -> real bridge -> FAR regression.

This test is stationary; its commands are observed, never sent to a robot.
Run in private localhost domain 220/221 after sourcing the tested overlay.
The candidate launch is inspected to recover the *real* effective profile;
only the selected candidate controller, bridge and FAR binaries are spawned.
"""
import argparse
import json
import math
from pathlib import Path
import time
import traceback

from test_unified_fixture import (Fixture, Processes, box_distance, effective_profile,
                                  rclpy, route_box_distance, require_isolation,
                                  ReliabilityPolicy, DurabilityPolicy)


def run(args):
    require_isolation()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    nodes = effective_profile(args.source_root.resolve(), args.launch_entry)
    processes = Processes(output)
    report = {'passed': False, 'cases': [], 'source_root': str(args.source_root.resolve()),
              'domain': int(__import__('os').environ['ROS_DOMAIN_ID']), 'localhost_only': True,
              'real_gate_started': False, 'real_robot_used': False, 'kinematic_simulation_phase': True,
              'sport_messages_published': False, 'only_closed_loop': args.only_closed_loop}
    fixture = None
    rclpy.init()
    started = time.monotonic()

    def record(name, **details):
        result = {'case': name, 'passed': True, **details}
        report['cases'].append(result)
        print(json.dumps({key: value for key, value in result.items()
                          if key not in ('trajectory', 'route_points')}), flush=True)

    try:
        processes.start('go2_grid_planner', args.planner, nodes['go2_grid_planner'])
        processes.start('pcd_far_real_bridge', args.bridge or args.source_root/'scripts/pcd_far_real_bridge.py',
                        nodes['pcd_far_real_bridge'])
        fixture = Fixture(processes, nodes['go2_grid_planner']['parameters'])
        fixture.wait(lambda: any(x['height'] == 1 and not x['points'] for x in fixture.received['canonical'])
                     and bool(fixture.received['snapshots'])
                     and fixture.received['snapshots'][-1]['height'] == 1
                     and fixture.received['snapshots'][-1]['ground_count'] > 0, 8.,
                     'No healthy empty canonical snapshot / FAR terrain before a goal')
        fixture.wait(lambda: len(fixture.received['canonical']) >= 4, 2., 'Too few canonical heartbeats')
        stamps = [x['stamp_ns'] for x in fixture.received['canonical']]
        fixture.require(all(b > a for a, b in zip(stamps, stamps[1:])),
                        'Canonical heartbeat timestamps are not strictly increasing')
        fixture.require(not any(x['points'] for x in fixture.received['far_paths']),
                        'FAR unexpectedly has a path before a synthetic test goal')
        record('canonical_raw_independent_of_goal', healthy_empty_snapshot=True,
               controller_launched_before_route=True)

        early_goal = fixture.phase('goal_without_far_subscriber')
        fixture.require(fixture.node.count_subscribers('/goal_point') == 0,
                        'Early-goal case unexpectedly has a FAR goal subscriber')
        fixture.click(3.8, 0.)
        fixture.wait(lambda: any(x['value'] == 'REJECTED_WAIT_FAR_GOAL_SUBSCRIBER'
                                for x in fixture.samples('click_status', early_goal)), 3.,
                     'Bridge silently accepted a goal while FAR was absent')
        fixture.require(not any(x['value'].startswith('ACCEPTED_FAR_GOAL')
                                for x in fixture.samples('click_status', early_goal)),
                        'Bridge accepted goal without a FAR subscriber')
        record('missing_far_subscriber_explicitly_rejects_goal')
        processes.start('far_planner', args.far, nodes['far_planner'])

        # Wait for explicit native graph readiness and discovery of its goal
        # subscription. A one-shot goal sent before DDS endpoint matching is
        # not a planning test and may be lost despite the UI bridge accepting.
        fixture.wait(lambda: any(x['value'].startswith('IDLE') for x in
                     fixture.received['far_status']) and any(endpoint.node_name == 'far_planner'
                     for endpoint in fixture.node.get_subscriptions_info_by_topic('/goal_point')),
                     15., 'Native FAR graph/goal subscription not ready for a test goal')
        fixture.spin(.2)
        # The fixture uses the production bridge, whose complete-snapshot
        # publisher is already reliable. Verify the actual DDS endpoints rather
        # than silently replacing this input with a best-effort test publisher.
        snapshot_topic = '/far_real/terrain_snapshot'
        subscribers = [endpoint for endpoint in fixture.node.get_subscriptions_info_by_topic(snapshot_topic)
                       if endpoint.node_name == 'far_planner']
        publishers = [endpoint for endpoint in fixture.node.get_publishers_info_by_topic(snapshot_topic)
                      if endpoint.node_name == 'pcd_far_real_bridge']
        fixture.require(len(subscribers) == 1 and len(publishers) == 1,
                        'Missing production bridge/FAR complete-snapshot endpoints')
        qos = subscribers[0].qos_profile
        fixture.require(qos.reliability == ReliabilityPolicy.RELIABLE and
                        qos.durability == DurabilityPolicy.VOLATILE,
                        'Unified FAR snapshot reader is not reliable/volatile')
        fixture.require(publishers[0].qos_profile.reliability == ReliabilityPolicy.RELIABLE,
                        'Production bridge snapshot publisher is not reliable')
        # DDS discovery need not expose history/depth; retain its value as
        # evidence without interpreting an unknown zero as the configured depth.
        record('complete_snapshot_reliable_reader', reported_depth=int(qos.depth),
               durability='volatile')

        # Static and live terrain are pure ground except for the explicitly
        # labelled new-obstacle invalidation phase. Initial detours must
        # therefore originate from the shared raw evidence alone.
        bounds = (.95, 1.35, -.20, .20)
        if not args.only_closed_loop:
            fixture.phase('clear_goal')
            fixture.click(3.8, 0.)
            fixture.wait(lambda: any(x['value'].startswith('ACCEPTED_FAR_GOAL')
                                    for x in fixture.samples('click_status')), 4., 'Synthetic goal not accepted')
            fixture.wait(lambda: any(len(x['points']) >= 2 and
                math.hypot(x['points'][-1][0]-3.8, x['points'][-1][1]) < .6
                for x in fixture.samples('far_paths')), args.route_timeout,
                'Native FAR did not produce the initial clear route')
            fixture.wait(lambda: fixture.moving_after(fixture.phase_started), 4.,
                         'Unified controller did not follow clear FAR route')
            record('native_far_clear_route', forward_command_observed=True)

            inserted = fixture.phase('raw_only_obstacle_insert')
            fixture.raw_box = bounds
            fixture.next['raw'] = 0.
            fixture.wait(lambda: any(x['height'] == 1 and any(
                bounds[0]-.07 <= p[0] <= bounds[1]+.07 and abs(p[1]) <= .4 and p[3] >= .9
                for p in x['points']) for x in fixture.samples('canonical')), 3.,
                'Raw-only obstacle missing from canonical shared map snapshot')
            fixture.wait(lambda: any(any(bounds[0]-.07 <= p[0] <= bounds[1]+.07 and
                abs(p[1]) <= .4 and p[3] >= .9 for p in x['points'])
                for x in fixture.samples('snapshots')), 3.,
                'Bridge did not include canonical raw-only obstacle in FAR terrain')
            fixture.spin(.4)
            fixture.wait(lambda: len(fixture.samples('commands', inserted+.25)) >= 2, 2.,
                         'Too few command samples after raw-brake deadline')
            linear = fixture.samples('commands', inserted+.25)
            fixture.require(len(linear) >= 2 and any(abs(x['v'])<1e-8 for x in
                fixture.samples('commands',inserted) if x['at']<=inserted+.25),
                'Raw-only obstacle did not initially brake within .25 seconds')
            checked_motion=0
            for command in linear:
                if abs(command['v'])<1e-8: continue
                # A safe new FAR detour may already be executable before this
                # observer receives the cloud. Do not demand a prolonged stop;
                # require fresh native guidance AND the actual 1.2 s sweep.
                paths=[p for p in fixture.samples('far_paths',inserted) if len(p['points'])>=2
                       and 0.<=command['source_stamp']-p['source_stamp']<=1.2
                       and route_box_distance(p['points'],bounds)>=.249]
                fixture.require(paths,'Translation resumed without a fresh collision-checked FAR detour')
                x,y,yaw=command['x'],command['y'],command['yaw'];sweep=[(x,y)]
                for _ in range(12):
                    w,v=command['w'],command['v'];angle=yaw+w*.1
                    if abs(w)<1e-9:x,y=x+v*.1*math.cos(yaw),y+v*.1*math.sin(yaw)
                    else:x,y=x+v/w*(math.sin(angle)-math.sin(yaw)),y+v/w*(math.cos(yaw)-math.cos(angle))
                    yaw=angle;sweep.append((x,y))
                fixture.require(route_box_distance(sweep,bounds)>=.249,
                                'Executable motion bypassed the actual forward swept clearance')
                checked_motion+=1
            record('raw_only_obstacle_shared_and_braked', translation_deadline_s=.25,
                   static_and_live_obstacle_points=0,checked_safe_resumed_commands=checked_motion)

            def good_detours():
                result = []
                for sample in fixture.samples('far_paths', inserted+.2):
                    points = sample['points']
                    if len(points) < 2 or math.hypot(points[-1][0]-3.8, points[-1][1]) >= .6:
                        continue
                    minimum = route_box_distance(points, bounds)
                    if minimum >= .249 and max(abs(p[1]) for p in points) >= .40:
                        result.append((sample, minimum))
                return result

            fixture.wait(lambda: bool(good_detours()), args.route_timeout,
                         'FAR never replanned a safe detour around raw-only shared obstacle')
            detour, minimum = good_detours()[-1]
            record('far_replans_raw_only_obstacle', minimum_route_clearance_m=minimum,
                   route_points=detour['points'])
            fixture.wait(lambda: any(abs(x['v'])+abs(x['w']) > .03 for x in
                fixture.samples('commands', detour['at'])), 4.,
                'Native FAR has a safe detour, but execution remained deadlocked')
            record('far_detour_execution_started', safe_route_execution_observed=True)

            # Sensor loss withdraws executable guidance immediately, but a
            # recovered complete observation must not flip a still-safe detour.
            retained_side = math.copysign(1.,max(detour['points'],key=lambda p:abs(p[1]))[1])
            paused = fixture.phase('short_sensor_pause_preserves_route_side')
            fixture.enabled['raw'] = False
            fixture.spin(.9)
            fixture.zero_after(paused+.75, 'Sensor pause did not withdraw motion')
            resumed = fixture.phase('sensor_pause_recovery_same_route')
            fixture.enabled['raw'] = True
            fixture.next['raw'] = 0.
            fixture.wait(lambda: len([p for p in fixture.samples('far_paths',resumed) if p['points']])>=5,
                         args.route_timeout, 'No recovered safe routes after sensor pause')
            recovered_paths=[p['points'] for p in fixture.samples('far_paths',resumed) if p['points']]
            fixture.require(all(math.copysign(1.,max(p,key=lambda q:abs(q[1]))[1])==retained_side
                                for p in recovered_paths), 'Safe FAR detour switched sides after a sensor pause')
            record('sensor_pause_preserves_revalidated_route_side',route_side=retained_side,
                   recovered_paths=len(recovered_paths))

            # A preference cannot hide a new obstacle on that side. Its old
            # geometry must be rejected and a new safe detour selected.
            blocked_bounds=(.95,1.35,-.20,.85) if retained_side>0. else (.95,1.35,-.85,.20)
            changed=fixture.phase('preferred_side_actually_blocked')
            fixture.require(route_box_distance(recovered_paths[-1],blocked_bounds)<.249,
                            'New-obstacle phase did not actually block the retained route')
            # Classified live terrain covers the route beyond the raw brake
            # admission rectangle, as the real terrain layer does.
            fixture.live_box=blocked_bounds;fixture.next['map']=0.
            def switched_safely():
                return [p for p in fixture.samples('far_paths',changed+.3) if len(p['points'])>=2
                        and route_box_distance(p['points'],blocked_bounds)>=.249]
            fixture.wait(lambda: bool(switched_safely()),args.route_timeout,
                         'A real new obstacle failed to revoke the retained route and select a safe alternative')
            replacement=switched_safely()[-1]['points']
            record('new_obstacle_revokes_route_preference',
                   new_route_side=math.copysign(1.,max(replacement,key=lambda q:abs(q[1]))[1]),
                   new_route_clearance_m=route_box_distance(replacement,blocked_bounds))
            fixture.live_box=None;fixture.next['map']=0.;fixture.spin(.6)

            cleared = fixture.phase('raw_obstacle_removed')
            cleared_stamp_ns = fixture.node.get_clock().now().nanoseconds
            fixture.raw_box = None
            fixture.next['raw'] = 0.
            # Callback delivery can lag behind publication when several large
            # clouds arrive together. Inspect the SAME early source-time
            # window after it has been received; an empty observer queue is
            # not evidence that the producer cleared its obstacle hold.
            fixture.wait(lambda: any(x['stamp_ns'] >= cleared_stamp_ns+400000000
                                     for x in fixture.received['canonical']), 2.,
                         'Insufficient canonical source-time progress to observe raw TTL')
            early = [x for x in fixture.received['canonical']
                     if cleared_stamp_ns+50000000 <= x['stamp_ns'] <= cleared_stamp_ns+220000000]
            fixture.require(early, 'No canonical source sample inside the early raw TTL window')
            fixture.require(all(x['height'] == 1 and x['points'] for x in early),
                            'Canonical raw TTL expired before the configured .35 second hold')
            fixture.wait(lambda: any(x['height'] == 1 and not x['points']
                                    for x in fixture.samples('canonical', cleared+.36)), 3.,
                         'Canonical obstacle did not disappear after valid clear observations')
            fixture.wait(lambda: any(x['ground_count'] > 0 and not x['points']
                                    for x in fixture.samples('snapshots', cleared+.4)), 3.,
                         'Bridge retained raw ghost obstacle after canonical removal')
            fixture.wait(lambda: any(abs(x['v'])+abs(x['w']) > .02 for x in
                fixture.samples('commands', cleared+.45)), args.route_timeout,
                         'Shared obstacle removal did not restore route execution')
            record('shared_ttl_removal_and_route_recovery', configured_hold_s=.35,
                   early_source_samples=[{'seconds_after_removal': (x['stamp_ns']-cleared_stamp_ns)*1e-9,
                                          'obstacle_count': len(x['points'])} for x in early])

            for source in ('raw', 'odom', 'live'):
                since = fixture.phase(source+'_source_dropout')
                fixture.enabled[source] = False
                fixture.spin(1.15)
                fixture.zero_after(since+.75, source+' source dropout did not fail closed')
                if source in ('raw', 'odom'):
                    fixture.require(any(x['height'] == 0 for x in fixture.samples('canonical', since+.6)),
                        source+' dropout did not invalidate canonical obstacle health')
                fixture.require(any(x['height'] == 0 for x in fixture.samples('snapshots', since+.75)),
                                source+' dropout did not send invalid FAR terrain sentinel')
                fixture.require(any(not x['points'] for x in fixture.samples('far_paths', since+.75)),
                                source+' dropout left a route advertised by FAR')
                waiting = [dict(token.split('=', 1) for token in x['value'].split() if '=' in token)
                           for x in fixture.samples('far_status', since+.75)
                           if x['value'].startswith('WAITING_FOR_FRESH_SNAPSHOT')]
                fixture.require(any(int(x.get('snapshot_callback_count', '0')) > 0 and
                                    x.get('snapshot_healthy') == '0' and
                                    x.get('snapshot_last_accepted') == '0' and
                                    x.get('snapshot_height') == '0' and
                                    'snapshot_recv_age' in x and 'snapshot_source_age' in x
                                    for x in waiting),
                                source+' dropout lacks FAR reader diagnostics for the invalid sentinel')
                record(source+'_source_dropout_fail_closed', zero_deadline_s=.75,
                       far_reader_wait=waiting[-1])
                recovered = fixture.phase(source+'_source_recovery')
                fixture.enabled[source] = True
                fixture.next['odom'] = fixture.next['raw'] = fixture.next['map'] = 0.
                fixture.wait(lambda: any(x['height'] == 1 for x in fixture.samples('canonical'))
                             and any(x['height'] == 1 for x in fixture.samples('snapshots')), 5.,
                             source+' source failed to recover healthy shared snapshots')
                fixture.wait(lambda: any(abs(x['v'])+abs(x['w']) > .02 for x in
                    fixture.samples('commands', recovered)), args.route_timeout,
                             source+' source recovery did not restore execution')
                record(source+'_source_recovery', motion_from_fresh_input=True)

            # Freeze the sole shared publisher while odometry/raw/live remain fresh.
            # Killing it would also stop the controller and would prove nothing;
            # instead stop only bridge consumption by suspending its process. FAR
            # must revoke its stale terrain path independently, and controller must
            # stop after the configured global route freshness deadline.
            since = fixture.phase('bridge_process_stalled')
            import os
            import signal
            bridge_process = processes.processes['pcd_far_real_bridge']
            os.kill(bridge_process.pid, signal.SIGSTOP)
            try:
                fixture.spin(1.6)
                fixture.zero_after(since+1.15, 'Stalled bridge left controller motion active')
                fixture.require(any(not x['points'] for x in fixture.samples('far_paths', since+.75)),
                                'FAR did not revoke route after shared terrain publisher stalled')
            finally:
                os.kill(bridge_process.pid, signal.SIGCONT)
            record('bridge_stall_revokes_route', zero_deadline_s=1.15)

        else:
            fixture.raw_box = bounds
            fixture.next['raw'] = 0.
            fixture.wait(lambda: any(x['points'] for x in fixture.received['canonical']) and
                         any(x['points'] for x in fixture.received['snapshots']), 5.,
                         'Raw-only obstacle did not reach canonical/FAR snapshot')
            fixture.click(3.8, 0.)
            fixture.wait(lambda: any(x['value'].startswith('ACCEPTED_FAR_GOAL')
                                    for x in fixture.received['click_status']), 4.,
                         'Synthetic closed-loop goal not accepted')
            fixture.wait(lambda: any(len(x['points']) >= 2 and
                math.hypot(x['points'][-1][0]-3.8, x['points'][-1][1]) < .6
                for x in fixture.received['far_paths']), args.route_timeout,
                'Native FAR produced no complete route for closed loop')

        # Exercise the complete actual FAR chain, not merely the existence of
        # a detour line. Ideal kinematics echo only observed controller output;
        # the synthetic gate never communicates with the Go2 SDK or Sport API.
        fixture.raw_box = bounds
        fixture.next['raw'] = 0.
        fixture.integrate = True
        fixture.feedback_zero = False
        since = fixture.phase('native_far_raw_box_closed_loop')
        trajectory = []
        minimum_clearance = [float('inf')]
        next_progress = [0.]
        def arrived():
            if time.monotonic() >= next_progress[0]:
                progress = {'phase': fixture.phase_name, 'state': fixture.state,
                            'control': fixture.received['control'][-1:] }
                (output/'live_state.json').write_text(json.dumps(progress)+'\n')
                print(json.dumps(progress), flush=True)
                next_progress[0] = time.monotonic()+5.
            point = (fixture.state['x'], fixture.state['y'])
            clearance = box_distance(point, bounds)-.25
            minimum_clearance[0] = min(minimum_clearance[0], clearance)
            fixture.require(clearance >= -.001,
                            'Actual FAR-chain virtual robot crossed the box planning footprint')
            trajectory.append({'x': point[0], 'y': point[1], 'yaw': fixture.state['yaw'],
                               'v': fixture.state['v'], 'w': fixture.state['w'],
                               'clearance': clearance})
            return math.hypot(point[0]-3.8, point[1]) <= .27
        fixture.wait(arrived, 65., 'Native FAR/bridge/controller failed to execute raw-only box detour')
        fixture.spin(.8)
        fixture.require(abs(fixture.state['v'])+abs(fixture.state['w']) < 1e-6,
                        'Native FAR-chain robot did not stop at goal')
        fixture.require(max(abs(point['y']) for point in trajectory) > .40,
                        'Native FAR-chain trajectory did not visibly detour around raw-only box')
        record('native_far_raw_box_closed_loop', elapsed_s=time.monotonic()-since,
               minimum_body_circle_clearance_m=minimum_clearance[0], allowed_numeric_penetration_m=.001,
               goal_distance_m=math.hypot(fixture.state['x']-3.8, fixture.state['y']),
               maximum_abs_y_m=max(abs(point['y']) for point in trajectory),
               trajectory=trajectory[::max(1, len(trajectory)//180)])
        fixture.require(fixture.node.count_publishers('/api/sport/request') == 0,
                        'Sport publisher present in private fixture')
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
    parser.add_argument('--far', type=Path, required=True)
    parser.add_argument('--bridge', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--launch-entry', default='system_real_robot_pcd_far_navigation_unified.launch.py')
    parser.add_argument('--route-timeout', type=float, default=30.)
    parser.add_argument('--only-closed-loop', action='store_true',
                        help='Fast diagnostic mode; final acceptance must run the complete suite')
    raise SystemExit(run(parser.parse_args()))
