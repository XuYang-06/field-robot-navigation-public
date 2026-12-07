#!/usr/bin/env python3
"""Check Sport cadence and watchdogs in localhost-only domain 198.

The gate's Sport output is always remapped to /cadence_test/sport_request.
No real drivers, robot SDK client, planner or robot motion are involved.
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def main():
    assert os.environ.get("ROS_DOMAIN_ID") == "198"
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert os.environ.get("RMW_IMPLEMENTATION") == "rmw_fastrtps_cpp"
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool, Int8, String
    from unitree_api.msg import Request
    from ament_index_python.packages import get_package_prefix
    rclpy.init()
    node = rclpy.create_node("private_sport_cadence_fixture")
    pubs = {"ready": node.create_publisher(Bool, "/localization_ready", 10),
            "raw": node.create_publisher(PointCloud2, "/utlidar/transformed_cloud", 10),
            "terrain": node.create_publisher(PointCloud2, "/terrain_map", 10),
            "odom": node.create_publisher(Odometry, "/state_estimation", 10),
            "command": node.create_publisher(TwistStamped, "/go2_ground_nav/cmd_vel_raw", 10),
            "stop": node.create_publisher(Int8, "/stop", 10)}
    requests, statuses = [], []
    def receive(m):
        requests.append((time.monotonic(), int(m.header.identity.api_id), m.parameter))
    subscriptions = [
        node.create_subscription(Request, "/cadence_test/sport_request", receive, 200),
        node.create_subscription(String, "/go2_ground_nav/gate_status",
                                 lambda m: statuses.append((time.monotonic(), m.data)), 100)]
    gate = Path(get_package_prefix("go2_ground_nav"))/"lib/go2_ground_nav/go2_sport_command_gate"
    output = Path("results/upstream_control_trial_20261016")
    output.mkdir(parents=True, exist_ok=True)
    process = None
    log = None
    enabled = dict(ready=True, raw=True, terrain=True, odom=True, command=True)
    speed = [.5]
    next_sensor = [0.]
    next_command = [0.]
    def pump(duration):
        until = time.monotonic()+duration
        while time.monotonic()<until:
            now = time.monotonic()
            if now >= next_sensor[0]:
                if enabled["ready"]:
                    m=Bool();m.data=True;pubs["ready"].publish(m)
                for key,frame in (("raw","body"),("terrain","map")):
                    if enabled[key]:
                        m=PointCloud2();m.header.frame_id=frame;pubs[key].publish(m)
                if enabled["odom"]:
                    m=Odometry();m.header.frame_id="map";pubs["odom"].publish(m)
                next_sensor[0]=now+.05
            if now >= next_command[0]:
                if enabled["command"]:
                    m=TwistStamped();m.header.frame_id="vehicle"
                    m.twist.linear.x=speed[0];m.twist.angular.z=.1
                    pubs["command"].publish(m)
                next_command[0]=now+.1
            rclpy.spin_once(node, timeout_sec=.005)
    def launch(motion, label):
        nonlocal process, log
        log=(output/(label+".log")).open("w")
        process=subprocess.Popen([str(gate), "--ros-args", "-r", "__node:=cadence_gate",
            "-p", "enable_motion:="+str(motion).lower(),
            "-p", "expected_existing_sport_publishers:=0", "-p", "max_speed:=0.5",
            "-p", "max_yaw_rate:=0.2", "-p", "publish_rate_hz:=50.0",
            "-r", "/api/sport/request:=/cadence_test/sport_request"], stdout=log, stderr=subprocess.STDOUT)
    def stop_process():
        nonlocal process, log
        if process is not None:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill();process.wait(timeout=2)
            assert process.returncode == 0, process.returncode
            process=None
        if log is not None:log.close();log=None
    report={"domain":198,"localhost_only":True,"sport_output_topic":"/cadence_test/sport_request",
            "real_robot_commands_published":False,"checks":{}}
    try:
        launch(True,"enabled")
        pump(2.)
        assert process.poll() is None
        assert statuses and statuses[-1][1] == "READY", statuses[-4:]
        begin=time.monotonic();pump(2.);end=time.monotonic()
        window=[item for item in requests if begin<=item[0]<=end]
        assert window and all(item[1]==1008 for item in window)
        hz=(len(window)-1)/(window[-1][0]-window[0][0])
        assert 45.<=hz<=55.,hz
        for _,_,payload in window:
            p=json.loads(payload);assert abs(p["x"]-.5)<1e-6 and p["y"]==0 and abs(p["z"]-.1)<1e-6
        report["checks"]["active_move_hz"]=hz
        report["checks"]["move_payload_preserved"]=True
        # Repeating at 50 Hz must not renew the original command timestamp.
        enabled["command"]=False;freeze=time.monotonic();pump(.65)
        assert statuses[-1][1]=="STOP_COMMAND_STALE",statuses[-4:]
        stale=next(t for t,status in statuses if t>=freeze and status=="STOP_COMMAND_STALE")
        assert stale-freeze<=.45,stale-freeze
        assert requests[-1][1]==1003
        report["checks"]["stale_command_stop_delay_s"]=stale-freeze
        enabled["command"]=True;pump(.3)
        assert statuses[-1][1]=="READY"
        speed[0]=.51;pump(.25)
        assert statuses[-1][1]=="STOP_COMMAND_EXCEEDS_LIMIT"
        assert requests[-1][1]==1003
        report["checks"]["overspeed_rejected"]=True
        speed[0]=.5;pump(.3)
        enabled["raw"]=False;freeze=time.monotonic();pump(.8)
        assert statuses[-1][1]=="STOP_INPUT_STALE_OR_NOT_READY"
        stopped=next(t for t,status in statuses if t>=freeze and status=="STOP_INPUT_STALE_OR_NOT_READY")
        assert stopped-freeze<=.62,stopped-freeze
        report["checks"]["stale_raw_stop_delay_s"]=stopped-freeze
        enabled["raw"]=True;pump(.3)
        m=Int8();m.data=1;pubs["stop"].publish(m);pump(.15)
        assert statuses[-1][1]=="STOP_LATCHED"
        m.data=0;pubs["stop"].publish(m);pump(.15)
        assert statuses[-1][1]=="STOP_LATCHED"
        report["checks"]["emergency_stop_remains_latched"]=True
        assert node.count_publishers("/api/sport/request")==0
        stop_process();pump(.5)
        shadow_start=time.monotonic()
        launch(False,"shadow")
        # A volatile status heartbeat may first be sent before DDS discovery.
        # Wait for a fresh shadow heartbeat instead of trusting an old status.
        shadow_deadline=time.monotonic()+3.
        while time.monotonic()<shadow_deadline and not any(
                t>=shadow_start and status=="STOP_SHADOW_MODE" for t,status in statuses):
            pump(.1)
        assert process.poll() is None
        assert any(t>=shadow_start and status=="STOP_SHADOW_MODE" for t,status in statuses)
        assert node.count_publishers("/cadence_test/sport_request")==0
        assert node.count_publishers("/api/sport/request")==0
        report["checks"]["shadow_sport_publishers"]=0
        report["passed"]=True
    finally:
        stop_process()
        node.destroy_node();rclpy.shutdown()
    (output/"gate_cadence_private.json").write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps(report,indent=2))


if __name__=="__main__":
    main()
