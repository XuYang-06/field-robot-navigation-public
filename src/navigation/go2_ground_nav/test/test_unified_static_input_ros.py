#!/usr/bin/env python3
"""Static-layer freshness/reconnect regression in localhost domain 220/221.

Reuses the production-profile fixture and launches only the isolated planner.
One synthetic route stays active throughout; no gate, driver or USB is opened.
"""
import argparse
import json
import os
from pathlib import Path
import re
import time
import traceback

from test_unified_fixture import (
    Duration, Fixture, Processes, cloud, effective_profile, rclpy, require_isolation)


class StaticInputFixture(Fixture):
    def __init__(self, processes, parameters):
        super().__init__(processes, parameters)
        self.enabled['static'] = False
        self.static_mode = 'fresh'
        self.next_static = 0.
        self.last_fresh_stamp = None
        self.received['static_injections'] = []

    def tick(self):
        super().tick()  # Raw, local ground, odometry, readiness and route stay live.
        now = time.monotonic()
        if self.static_mode == 'drop' or now < self.next_static:
            return
        ros_now = self.node.get_clock().now()
        if self.static_mode == 'replay':
            self.require(self.last_fresh_stamp is not None, 'No retained sample to replay')
            stamp = self.last_fresh_stamp
        elif self.static_mode == 'stale':
            stamp = (ros_now - Duration(seconds=1.30)).to_msg()
        elif self.static_mode == 'future':
            stamp = (ros_now + Duration(seconds=2.)).to_msg()
        elif self.static_mode == 'zero':
            stamp = type(ros_now.to_msg())()
        else:
            self.require(self.static_mode == 'fresh', 'Unknown static injection mode')
            stamp = ros_now.to_msg()
            self.last_fresh_stamp = stamp
        self.pub['static_local'].publish(cloud('map', self.ground, stamp))
        self.append('static_injections', mode=self.static_mode,
                    stamp_ns=stamp.sec * 1000000000 + stamp.nanosec)
        self.next_static = now + .095

    def static_phase(self, mode, label):
        self.static_mode, self.next_static = mode, 0.
        return self.phase(label)


def run(args):
    require_isolation()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    # A fresh log is needed to prove that THIS process rebuilt and received
    # the retained sample, not merely that an earlier run logged a reconnect.
    if (output / 'go2_grid_planner.log').exists():
        raise RuntimeError('Use a new output directory for this regression')
    definitions = effective_profile(args.source_root.resolve(), args.launch_entry)
    parameters = dict(definitions['go2_grid_planner']['parameters'])
    # The original Go2 fixture leaves these diagnostics disabled. Enable only
    # observation; all control, sensor and freshness parameters remain intact.
    original_log_interval = parameters.get('diagnostics.callback_log_interval_sec', 0.)
    parameters['diagnostics.callback_log_interval_sec'] = .5
    processes, fixture = Processes(output), None
    report = {'passed': False, 'cases': [], 'domain': int(os.environ['ROS_DOMAIN_ID']),
              'localhost_only': True, 'real_robot_used': False, 'real_gate_started': False,
              'sport_messages_published': False, 'synthetic_route_count': 1,
              'reset_messages_published': 0, 'odometry_integration': False,
              'diagnostics_override': {'original_interval_sec': original_log_interval,
                                       'test_interval_sec': .5}}
    started = time.monotonic()
    rclpy.init()
    cached_diagnostic, next_read = {}, 0.

    def diagnostic():
        nonlocal cached_diagnostic, next_read
        if time.monotonic() >= next_read:
            path = output / 'go2_grid_planner.log'
            reconnect_received = None
            for line in path.read_text(errors='replace').splitlines() if path.exists() else []:
                match = re.search(
                    r'Static terrain reader stale; rebuilding subscription \(received=(\d+)\)', line)
                if match:
                    reconnect_received = int(match.group(1))
                if 'Planner callbacks:' not in line or 'static_received=' not in line:
                    continue
                fields = dict(re.findall(r'(\w+)=([^\s]+)', line))
                cached_diagnostic = {key: float(fields[key]) for key in (
                    'static_received', 'static_age', 'static_source_age', 'static_reconnects')}
            if reconnect_received is not None:
                cached_diagnostic['last_reconnect_received'] = reconnect_received
            next_read = time.monotonic() + .15
        return cached_diagnostic

    def record(case, **details):
        item = {'case': case, 'passed': True, **details}
        report['cases'].append(item)
        print(json.dumps(item), flush=True)

    def require_other_inputs_live(since):
        samples = fixture.samples('canonical', since)
        healthy = [sample for sample in samples if sample['height'] == 1]
        fixture.require(len(healthy) >= 5 and
                        samples and all(sample['height'] == 1 for sample in samples[-3:]),
                        'Raw/odometry/readiness failed during static-only test')
        fixture.require(fixture.enabled['live'], 'Live terrain was disabled')
        fixture.require(any(sample['value'] == 'STOP_STATIC_PCD_TERRAIN_MISSING_OR_EMPTY'
                            for sample in fixture.samples('control', since)),
                        'Stop was not attributed to static terrain')

    def recover(label):
        since = fixture.static_phase('fresh', label)
        def sustained_motion():
            commands = fixture.samples('commands', since + .2)
            return len(commands) >= 3 and all(sample['v'] > .02 for sample in commands[-3:])
        fixture.wait(sustained_motion, 5.,
                     'Fresh static input did not resume the same route without reset or new goal')
        fixture.require(fixture.route_points == route and not fixture.empty_route,
                        'Static recovery changed the route')
        return since

    try:
        processes.start('go2_grid_planner', args.planner, definitions['go2_grid_planner'],
                        parameters=parameters)
        fixture = StaticInputFixture(processes, parameters)
        fixture.spin(1.3)
        route = [(i * .1, 0.) for i in range(31)]
        fixture.synthetic_route(route)
        fixture.wait(lambda: fixture.moving_after(fixture.phase_started), 5.,
                     'No baseline clear-route command')
        fixture.wait(lambda: diagnostic().get('static_received', 0.) > 0., 4.,
                     'Planner static-input diagnostics unavailable')
        record('baseline_motion', diagnostic=diagnostic().copy())

        # Leave the original transient-local writer alive. Rebuilding the
        # reader must redeliver its retained old sample without granting motion.
        before = diagnostic().copy()
        since = fixture.static_phase('drop', 'static_dropout_and_retained_reconnect')
        fixture.spin(3.3)
        fixture.wait(lambda: diagnostic().get('static_reconnects', 0.) >
                     before['static_reconnects'] and
                     diagnostic().get('static_received', 0.) >
                     diagnostic().get('last_reconnect_received', float('inf')),
                     3., 'No observed reader rebuild and retained sample reception')
        # Receipt age can be young after redelivery; source age must stay old.
        fixture.require(diagnostic()['static_source_age'] > 1.2,
                        'Retained redelivery unexpectedly obtained a fresh source stamp')
        stopped = fixture.zero_after(since + 1.55,
                                     'Retained stale static terrain resurrected a command')
        require_other_inputs_live(since + 1.55)
        fixture.require(not fixture.samples('static_injections', since),
                        'Dropout accidentally continued publishing static terrain')
        record('dropout_reconnect_does_not_refresh_source',
               elapsed_s=time.monotonic() - since, zero_command_samples=stopped,
               diagnostic=diagnostic().copy())

        # Repeated reception must not disguise stale/future/zero source time.
        # Keep each writer active and prove reception through planner counters,
        # so an unrelated DDS dropout cannot make these negative tests pass.
        for mode in ('replay', 'stale', 'future', 'zero'):
            if mode != 'replay':
                recover('fresh_before_' + mode)
            before = diagnostic().copy()
            since = fixture.static_phase(mode, 'static_' + mode + '_received_frequently')
            fixture.spin(3.)
            def invalid_received():
                current = diagnostic()
                if (current.get('static_received', 0.) < before['static_received'] + 5 or
                        current.get('static_age', 99.) > .5):
                    return False
                source_age = current.get('static_source_age', 0.)
                return source_age < -.05 if mode == 'future' else source_age > 1.2
            fixture.wait(invalid_received, 3.,
                         'No fresh receipts carrying the deliberately invalid source stamp')
            stopped = fixture.zero_after(since + .5, 'Invalid static source time allowed motion: ' + mode)
            require_other_inputs_live(since + .5)
            injections = fixture.samples('static_injections', since)
            fixture.require(len(injections) >= 10, 'Insufficient repeated invalid static samples')
            if mode in ('replay', 'zero'):
                fixture.require(len({item['stamp_ns'] for item in injections}) == 1,
                                'Fixed source stamp changed during replay')
            record('received_' + mode + '_source_is_rejected',
                   zero_command_samples=stopped, injected_samples=len(injections),
                   diagnostic=diagnostic().copy())

        since = recover('final_fresh_static_same_goal')
        fixture.spin(.6)
        fixture.require(fixture.moving_after(since), 'Final same-goal recovery produced no motion')
        record('fresh_static_resumes_same_goal', route_points=route,
               reset_messages=0, elapsed_s=time.monotonic() - since)
        fixture.require(fixture.node.count_publishers('/api/sport/request') == 0,
                        'Unexpected Sport publisher')
        report['passed'] = True
    except Exception:
        report['failure'] = traceback.format_exc()
        print(report['failure'], flush=True)
    finally:
        report['elapsed_s'] = time.monotonic() - started
        report['launched'] = processes.records
        if fixture is not None:
            report['observations'] = fixture.received
            report['final_state'] = fixture.state
            report['last_diagnostic'] = diagnostic()
            report['sport_publishers'] = fixture.node.count_publishers('/api/sport/request')
        processes.close()
        if fixture is not None:
            fixture.close()
        rclpy.shutdown()
        (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-root', type=Path, required=True)
    parser.add_argument('--planner', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--launch-entry', default='system_real_robot_pcd_far_navigation_unified.launch.py')
    raise SystemExit(run(parser.parse_args()))
