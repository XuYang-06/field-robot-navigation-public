#!/usr/bin/env python3
"""Regression for observed Go2 stalls; private DDS only, no Sport publisher."""
import argparse,json,math,time,traceback
from pathlib import Path
from rclpy.duration import Duration
from test_unified_fixture import (Fixture,Processes,cloud,effective_profile,rclpy,
                                  box_distance,require_isolation)

def dense(a,b):
    n=max(1,int(math.ceil(math.hypot(b[0]-a[0],b[1]-a[1])/.1)))
    return [(a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n) for i in range(n+1)]

def run(args):
    require_isolation();output=args.output.resolve();output.mkdir(parents=True,exist_ok=True)
    definitions=effective_profile(args.source_root,args.launch_entry)
    processes=Processes(output);fixture=None;rclpy.init()
    report={'passed':False,'cases':[],'domain':int(__import__('os').environ['ROS_DOMAIN_ID']),
            'localhost_only':True,'real_robot_used':False,'sport_messages_published':False}
    def record(case,**details):
        item={'case':case,'passed':True,**details};report['cases'].append(item);print(json.dumps(item),flush=True)
    def reset():
        fixture.integrate=False;fixture.route_enabled=False;fixture.raw_box=None;fixture.sensor_points=None
        fixture.route_wobble=False;fixture.odom_source_delay=0.
        fixture.state.update(x=0.,y=0.,yaw=0.,v=0.,w=0.,command_time=0.)
        fixture.reset();fixture.spin(.6)
    try:
        processes.start('go2_grid_planner',args.planner,definitions['go2_grid_planner'])
        fixture=Fixture(processes,definitions['go2_grid_planner']['parameters'])
        fixture.wait(lambda:any(s['height']==1 for s in fixture.received['canonical']),8.,'No healthy canonical input')
        # Recorded front-right geometry. A .1 rad route heading used to produce
        # only .09 rad/s pure yaw forever, below the physical execution floor.
        bounds=(1.06,1.23,-.24,-.17);fixture.raw_box=bounds
        fixture.actuator_deadband=.15;fixture.integrate=True;fixture.feedback_zero=False
        fixture.synthetic_route(dense((0.,0.),(3.8,.4)))
        since=fixture.phase('recorded_front_right_obstacle')
        fixture.wait(lambda:any(s['v']>=.15-1e-8 for s in fixture.samples('commands',since)),4.,
                     'Recorded side obstacle still deadlocks forward motion with a .15 actuator deadband')
        minimum=[float('inf')]
        def arrived():
            clearance=box_distance((fixture.state['x'],fixture.state['y']),bounds)-.25
            minimum[0]=min(minimum[0],clearance)
            fixture.require(clearance>=-.001,'Recorded side-obstacle trajectory violated body clearance')
            return math.hypot(fixture.state['x']-3.8,fixture.state['y']-.4)<=.26
        fixture.wait(arrived,32.,'Recorded side-obstacle goal was not completed')
        fixture.spin(.6)
        commands=fixture.samples('commands',since)
        fixture.require(abs(fixture.state['v'])+abs(fixture.state['w'])<1e-6,'Did not stop at goal')
        for sample in commands:
            fixture.require(sample['v']==0. or abs(sample['v'])>=.15-1e-8,'Sub-executable linear command published')
            fixture.require(sample['w']==0. or abs(sample['w'])>=.15-1e-8,'Sub-executable yaw command published')
        record('recorded_side_obstacle_with_execution_deadband',minimum_clearance_m=minimum[0],
               elapsed_s=time.monotonic()-since,actuator_deadband=.15)

        reset();fixture.route_enabled=True;fixture.route_wobble=True
        fixture.synthetic_route(dense((0.,0.),(3.8,0.)))
        fixture.spin(.8);since=fixture.phase('small_route_noise');fixture.spin(3.)
        commands=fixture.samples('commands',since)
        fixture.require(len(commands)>=15 and all(s['v']>=.15-1e-8 and abs(s['w'])<1e-8 for s in commands),
                        'Small route jitter caused stops or repeated steering corrections')
        record('small_route_jitter_no_command_chatter',command_samples=len(commands))

        reset();fixture.raw_box=bounds;fixture.odom_source_delay=.34
        fixture.spin(2.);since=fixture.phase('legitimate_lio_delay');fixture.spin(3.)
        canonical=fixture.samples('canonical',since)
        fixture.require(len(canonical)>=15 and all(s['height']==1 for s in canonical),
                        'Legitimate .34 s source-aligned LIO delay flickered canonical health')
        fixture.require(all(s['points'] for s in canonical),'Delayed fusion incorrectly cleared a visible obstacle')
        record('delayed_pose_fusion_stays_healthy',odom_source_delay_s=.34,healthy_samples=len(canonical))

        fixture.raw_box=None;fixture.sensor_points=None;fixture.route_enabled=True
        checked=[]
        for label,goal,points in [
                ('front',(3.8,0.),[(.28,.02,-.10,1.),(.30,.02,-.10,1.)]),
                ('turn_outside_old_rectangle',(3.8,2.85),[(.28,.30,-.10,1.),(.30,.31,-.10,1.)])]:
            fixture.sensor_points=None;fixture.spin(1.2)
            fixture.synthetic_route(dense((0.,0.),goal))
            fixture.wait(lambda:fixture.state['v']>=.15-1e-8 and
                         (label=='front' or fixture.state['w']>.15),3.,
                         'No actual translating arc before immediate raw brake test')
            if label!='front':
                # Supported side points beyond both the old .24m rectangle
                # and the commanded positive-y arc must not cause a stop.
                safe_since=fixture.phase('safe_points_outside_swept_arc')
                fixture.sensor_points=[(.28,-.8,-.10,1.),(.30,-.79,-.10,1.)]
                fixture.next['raw']=0.;fixture.spin(.3)
                safe_commands=fixture.samples('commands',safe_since+.15)
                fixture.require(safe_commands and all(s['v']>=.15-1e-8 for s in safe_commands),
                                'Safe side points became an unconditional raw stop')
            since=fixture.phase('new_raw_obstacle_before_lio_pose_'+label)
            inserted_ns=fixture.node.get_clock().now().nanoseconds
            fixture.sensor_points=points;fixture.next['raw']=0.
            fixture.spin(.3)
            early=[s for s in fixture.samples('commands',since) if
                   inserted_ns*1e-9<=s['source_stamp']<=inserted_ns*1e-9+.25 and abs(s['v'])<1e-8]
            fixture.require(early,'New raw obstacle did not brake before delayed LIO fusion: '+label)
            checked.append(label)
        record('raw_sweep_brakes_before_pose_fusion',pose_delay_s=.34,brake_deadline_s=.25,
               checked_geometries=checked,safe_side_points_do_not_brake=True)

        fixture.sensor_points=None;fixture.raw_box=bounds
        fixture.odom_source_delay=0.;fixture.spin(1.);since=fixture.phase('replayed_raw_packets')
        until=time.monotonic()+3.;next_bad=0.
        while time.monotonic()<until:
            fixture.tick()
            if time.monotonic()>=next_bad:
                old=(fixture.node.get_clock().now()-Duration(seconds=1.)).to_msg()
                fixture.pub['raw'].publish(cloud('body',[(2.,2.,-.6,0.)],old,raw=True));next_bad=time.monotonic()+.095
        canonical=fixture.samples('canonical',since)
        fixture.require(len(canonical)>=15 and all(s['height']==1 for s in canonical),
                        'Old raw replay invalidated newer fresh obstacle evidence')
        record('old_raw_replay_does_not_revoke_fresh_snapshot',healthy_samples=len(canonical))

        since=fixture.phase('actual_raw_dropout');fixture.enabled['raw']=False;fixture.spin(1.)
        fixture.require(any(s['height']==0 for s in fixture.samples('canonical',since+.6)),
                        'Real source loss did not invalidate the canonical snapshot')
        fixture.zero_after(since+.75,'Real raw dropout did not stop')
        record('actual_source_dropout_still_stops',zero_deadline_s=.75)

        fixture.enabled['raw']=True;fixture.raw_box=None;fixture.sensor_points=[(-.24,.18,-.05,1.),(-.23,.18,-.05,1.)]
        fixture.route_enabled=True;fixture.route_wobble=False;fixture.synthetic_route(dense((0.,0.),(3.8,0.)))
        since=fixture.phase('near_body_obstacle');fixture.spin(.8)
        fixture.zero_after(since+.25,'Minimum executable speed overrode an actual near-body obstacle')
        record('near_body_obstacle_overrides_execution_floor',zero_deadline_s=.25)
        fixture.require(fixture.node.count_publishers('/api/sport/request')==0,'Unexpected Sport publisher')
        report['passed']=True
    except Exception:
        report['failure']=traceback.format_exc();print(report['failure'],flush=True)
    finally:
        report['launched']=processes.records
        if fixture:
            report['observations']=fixture.received;report['sport_publishers']=fixture.node.count_publishers('/api/sport/request')
        processes.close()
        if fixture:fixture.close()
        rclpy.shutdown();(output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    return 0 if report['passed'] else 1
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-root',type=Path,required=True);parser.add_argument('--planner',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--launch-entry',default='system_real_robot_pcd_far_navigation_unified.launch.py')
    raise SystemExit(run(parser.parse_args()))
