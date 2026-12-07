#!/usr/bin/env python3
"""Domain-166 closed-loop regression: real grid controller + gate + fake Sport.

Usage: source tested overlay, then pass absolute planner and gate executables.
Synthetic map perception and dense global paths isolate local return behavior;
movement is integrated from the gate's Sport requests, never raw cmd_vel.
"""
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import time

os.environ.update(ROS_DOMAIN_ID="166", ROS_LOCALHOST_ONLY="1", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
for key in ("CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
    os.environ.pop(key, None)

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path as NavPath
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Empty, Header, String
from unitree_api.msg import Request


def cloud(frame, points):
    return PointCloud2(header=Header(frame_id=frame), height=1, width=len(points),
        fields=[PointField(name=name, offset=i*4, datatype=7, count=1)
                for i, name in enumerate(("x", "y", "z", "intensity"))],
        is_bigendian=False, point_step=16, row_step=len(points)*16, is_dense=True,
        data=b"".join(struct.pack("<ffff", *point) for point in points))


def main():
    if len(sys.argv) != 4:
        raise SystemExit("usage: test_bidirectional_tracking_ros.py PLANNER GATE FRESH_OUTPUT_DIRECTORY")
    output = Path(sys.argv[3]).resolve()
    output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node("bidirectional_private_fake_sport_test")
    assert node.count_publishers("/api/sport/request") == 0
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                          reliability=ReliabilityPolicy.RELIABLE)
    state = {"x": 0., "y": 0., "yaw": 0., "vx": 0., "wz": 0., "request_at": 0.,
             "planner": "", "control": "", "gate": "", "phase": "startup"}
    commands, samples, reports, subscriptions = [], [], [], []

    def sport(message):
        state["vx"] = state["wz"] = 0.
        state["request_at"] = time.monotonic()
        if message.header.identity.api_id == 1008:
            values = json.loads(message.parameter)
            assert abs(float(values["y"])) < 1e-8
            state["vx"], state["wz"] = float(values["x"]), float(values["z"])
        commands.append((time.monotonic(), state["phase"], state["vx"], state["wz"]))

    subscriptions.append(node.create_subscription(Request, "/bidirectional_test/sport_request", sport, 10))
    for key, topic in (("planner", "/go2_ground_nav/status"),
                       ("control", "/go2_ground_nav/control_status"),
                       ("gate", "/go2_ground_nav/gate_status")):
        subscriptions.append(node.create_subscription(String, topic,
            lambda message, key=key: state.update({key: message.data}), 10))
    odom_pub = node.create_publisher(Odometry, "/state_estimation", qos_profile_sensor_data)
    terrain_pub = node.create_publisher(PointCloud2, "/terrain_map", qos_profile_sensor_data)
    static_pub = node.create_publisher(PointCloud2, "/bidirectional_test/static_terrain", retained)
    raw_pub = node.create_publisher(PointCloud2, "/utlidar/transformed_cloud", qos_profile_sensor_data)
    ready_pub = node.create_publisher(Bool, "/localization_ready", 10)
    route_pub = node.create_publisher(NavPath, "/bidirectional_test/global_path", 10)
    reset_pub = node.create_publisher(Empty, "/go2_ground_nav/reset_navigation", 10)
    pose_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    log_planner = (output / "planner.log").open("w")
    log_gate = (output / "gate.log").open("w")
    planner = subprocess.Popen([sys.argv[1], "--ros-args", "-p", "competition.enabled:=true",
        "-p", "competition.recovery_enabled:=true",
        "-p", "grid.inflation_radius:=0.25", "-p", "grid.precise_inflation:=true",
        "-p", "grid.resolution:=0.10", "-p", "grid.minimum_ground_hits:=1",
        "-p", "control.max_speed:=0.10", "-p", "control.max_yaw_rate:=0.20",
        "-p", "control.goal_tolerance:=0.25", "-p", "control.allow_reverse:=true",
        "-p", "control.reverse_max_speed:=0.08", "-p", "raw.forward_max_x:=0.60",
        "-p", "raw.forward_half_width:=0.24", "-p", "raw.turning_half_width:=0.28",
        "-p", "raw.obstacle_hold_seconds:=0.35",
        "-p", "global_route.path_topic:=/bidirectional_test/global_path",
        "-p", "global_route.static_terrain_topic:=/bidirectional_test/static_terrain"],
        stdout=log_planner, stderr=subprocess.STDOUT)
    gate = subprocess.Popen([sys.argv[2], "--ros-args", "-p", "enable_motion:=true",
        "-p", "expected_existing_sport_publishers:=0", "-p", "max_speed:=0.10",
        "-p", "max_yaw_rate:=0.20", "-r", "/api/sport/request:=/bidirectional_test/sport_request"],
        stdout=log_gate, stderr=subprocess.STDOUT)
    ground = [(ix*.1, iy*.1, 0., 0.) for ix in range(-35, 36) for iy in range(-35, 36)]
    obstacles = []
    route = None
    previous = time.monotonic()
    started, last_cloud, last_route = previous, 0., 0.

    def tick():
        nonlocal previous, last_cloud, last_route
        now = time.monotonic()
        assert now-started < 75., "closed-loop regression exceeded 75s"
        assert planner.poll() is None and gate.poll() is None, "node exited, inspect logs"
        assert node.count_publishers("/api/sport/request") == 0, "original Sport publisher detected"
        dt, previous = min(.05, now-previous), now
        vx, wz = (state["vx"], state["wz"]) if now-state["request_at"] < .35 else (0., 0.)
        yaw = state["yaw"]
        if abs(wz) < 1e-9:
            state["x"] += vx*dt*math.cos(yaw)
            state["y"] += vx*dt*math.sin(yaw)
        else:
            state["x"] += vx/wz*(math.sin(yaw+wz*dt)-math.sin(yaw))
            state["y"] += vx/wz*(math.cos(yaw)-math.cos(yaw+wz*dt))
        state["yaw"] += wz*dt
        c, s = math.cos(state["yaw"]), math.sin(state["yaw"])
        stamp = node.get_clock().now().to_msg()
        odom = Odometry(header=Header(frame_id="map", stamp=stamp))
        odom.pose.pose.position.x, odom.pose.pose.position.y = state["x"]+.22*c, state["y"]+.22*s
        odom.pose.pose.position.z = .5
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(state["yaw"]/2), math.cos(state["yaw"]/2)
        odom_pub.publish(odom)
        ready_pub.publish(Bool(data=True))
        if now-last_cloud > .09:
            last_cloud = now
            terrain = cloud("map", ground + obstacles)
            terrain.header.stamp = stamp
            terrain_pub.publish(terrain)
            static_pub.publish(cloud("map", ground))
            raw = []
            for x, y, z, intensity in obstacles:
                dx, dy = x-state["x"], y-state["y"]
                raw.append((c*dx+s*dy-.22, -s*dx+c*dy, z-.5, intensity))
            raw_pub.publish(cloud("body", raw))
        if route is not None and now-last_route > .18:
            route.header.stamp = stamp
            route_pub.publish(route)
            last_route = now
        samples.append({"time": now-started, **state})
        rclpy.spin_once(node, timeout_sec=.015)

    def spin(duration):
        until = time.monotonic()+duration
        while time.monotonic() < until:
            tick()

    def start_goal(x, y):
        nonlocal route, last_route
        route = NavPath(header=Header(frame_id="map"))
        n = max(1, math.ceil(math.hypot(x-state["x"], y-state["y"])/.10))
        for i in range(n+1):
            pose = PoseStamped(header=Header(frame_id="map"))
            pose.pose.position.x = state["x"]+(x-state["x"])*i/n
            pose.pose.position.y = state["y"]+(y-state["y"])*i/n
            pose.pose.position.z = .5
            pose.pose.orientation.w = 1.
            route.poses.append(pose)
        last_route = 0.

    def reset_pose():
        nonlocal route
        route = None
        reset_pub.publish(Empty())
        spin(.35)
        state.update(x=0., y=0., yaw=0., vx=0., wz=0.)
        pose = PoseWithCovarianceStamped(header=Header(frame_id="map"))
        pose.pose.pose.orientation.w = 1.
        pose_pub.publish(pose)
        spin(.55)

    def phase(name):
        state["phase"] = name
        return time.monotonic()

    def recent(since):
        return [entry for entry in commands if entry[0] > since]

    def require(condition, message):
        if not condition:
            raise AssertionError(message + "; state=" + repr(state))

    def arrive(goal, timeout):
        until = time.monotonic()+timeout
        while time.monotonic() < until:
            tick()
            if state["planner"] == "GOAL_REACHED" or (math.hypot(state["x"]-goal[0], state["y"]-goal[1]) <= .255
                    and state["control"] == "WAIT_GOAL"):
                spin(.35)
                return
        raise AssertionError("goal not reached: " + repr(state))

    try:
        spin(1.2)
        phase("outbound")
        start_goal(.8, 0.)
        arrive((.8, 0.), 10.)
        outbound_x = state["x"]
        require(outbound_x > .5, "outbound fake Sport movement missing")
        since = phase("return_to_start")
        start_goal(0., 0.)
        arrive((0., 0.), 10.)
        backwards = [entry for entry in recent(since) if entry[2] < -.001]
        require(backwards and state["x"] < .255 and outbound_x-state["x"] > .25,
                "return goal did not integrate negative Sport velocity to arrival")
        require(max(abs(entry[2]) for entry in backwards) <= .080001,
                "negative Sport command exceeded reverse speed cap")
        reports.append({"case": "out_and_back", "outbound_x": outbound_x, "return_x": state["x"],
                        "negative_requests": len(backwards), "max_reverse_speed": max(-x[2] for x in backwards)})
        print("PASS: actual gate/fake Sport out-and-back, negative vx capped at .08, arrival then zero", flush=True)

        obstacles[:] = [(-.20, .27, .50, .50), (-.19, .27, .50, .50)]
        reset_pose()
        phase("side_obstacle_reverse")
        start_goal(-.8, 0.)
        spin(2.)
        require(state["x"] < -.065 and abs(state["yaw"]) < .01,
                "side obstacle still blocked supported straight reverse")
        require(state["control"] == "REVERSE_STRAIGHT_DEPARTURE", "reverse departure status missing")
        reports.append({"case": "side_obstacle_reverse", "x": state["x"], "yaw": state["yaw"]})
        reset_pose()
        since = phase("side_obstacle_turn")
        start_goal(0., -1.)
        spin(1.2)
        require(all(abs(entry[2])+abs(entry[3]) < 1e-8 for entry in recent(since+.4)),
                "side obstacle permitted blocked in-place rotation")
        print("PASS: side obstacle permits swept straight reverse and still vetoes blocked rotation", flush=True)

        obstacles.extend([(-.45, .0, .50, .50), (-.46, .01, .50, .50)])
        reset_pose()
        since = phase("rear_obstacle_brake")
        start_goal(-.8, 0.)
        spin(1.3)
        require(all(entry[2] >= -1e-8 for entry in recent(since+.4)),
                "rear obstacle allowed an unchecked negative Sport request")
        require(abs(state["x"])+abs(state["y"]) < .01, "front/rear constrained scene moved")
        obstacles[:] = obstacles[:2]
        spin(1.)
        require(state["vx"] < -.001, "cleared rear obstacle did not restore return movement")
        reports.append({"case": "rear_brake_then_clear", "recovered_vx": state["vx"]})
        print("PASS: rear obstacle blocks reverse, then removal resumes valid return", flush=True)

        phase("explicit_reset")
        route = None
        before_reset = state["x"]
        reset_pub.publish(Empty())
        spin(.35)
        since = time.monotonic()
        spin(.8)
        require(all(abs(entry[2])+abs(entry[3]) < 1e-8 for entry in recent(since)),
                "explicit reset retained motion toward old goal")
        require(abs(state["x"]-before_reset) < .025, "reset allowed excessive old-goal motion")
        # Identical endpoint is a new explicit task after reset, not a completed
        # path heartbeat. This must not stay locked by old completion/recovery.
        phase("same_goal_after_reset")
        start_goal(-.8, 0.)
        spin(1.)
        require(state["vx"] < -.001, "new same-endpoint task remained locked after reset")
        reports.append({"case": "reset_and_same_goal", "resumed_vx": state["vx"]})
        print("PASS: reset stops old goal; new same-endpoint route resumes", flush=True)

        # Front-only returns are outside the 25cm circle but inside the close
        # turning envelope. Recover early instead of permanently waiting for a
        # turn that the front box makes impossible. Both raw points exceed the
        # sensor-centred minimum range and have a supported neighbour.
        obstacles[:] = [(.36, .23, .50, .50), (.37, .24, .50, .50)]
        reset_pose()
        since = phase("front_turning_envelope_recovery")
        start_goal(1., -.50)
        spin(2.0)
        near_samples = [sample for sample in samples if sample["phase"] == state["phase"]]
        recovery_samples = [sample for sample in near_samples
                            if sample["control"] == "COMPETITION_REVERSE_RECOVERY"]
        require(recovery_samples and min(sample["x"] for sample in recovery_samples) < -.05,
                "front turning-envelope intrusion did not produce bounded actual retreat")
        require(min(sample["x"] for sample in recovery_samples) > -.401,
                "early retreat exceeded its 40cm budget")
        require(all(abs(sample["yaw"]) < .01 for sample in recovery_samples),
                "early retreat rotated while the turning envelope was occupied")
        reports.append({"case": "front_turning_envelope_recovery",
                        "recovery_samples": len(recovery_samples),
                        "max_retreat_m": -min(sample["x"] for sample in recovery_samples)})
        obstacles.extend([(-.36, .23, .50, .50), (-.37, .23, .50, .50)])
        reset_pose()
        since = phase("front_turning_envelope_rear_block")
        start_goal(1., -.50)
        spin(1.2)
        require(all(entry[2] >= -1e-8 for entry in recent(since+.4)),
                "early turning-envelope recovery ignored a rear obstacle")
        require(abs(state["x"])+abs(state["y"]) < .01,
                "front-plus-rear envelope scene moved")
        reports.append({"case": "early_recovery_rear_block", "stopped": True})
        print("PASS: front-only turning intrusion retreats early; rear evidence blocks the retreat", flush=True)

        # A spent/failed retreat is not an authorization to repeat recovery,
        # but it must not veto an independently safe ordinary departure. Do
        # not reset or publish a new goal: retain the same task and budget.
        obstacles[:] = [(-.20, .27, .50, .50), (-.21, .28, .50, .50)]
        before_departure = state["x"]
        since = phase("spent_recovery_ordinary_departure")
        spin(1.6)
        require(state["x"]-before_departure > .03,
                "spent recovery budget permanently suppressed safe ordinary tracking")
        require(all(entry[2] >= -1e-8 for entry in recent(since+.4)),
                "spent recovery budget started another autonomous retreat")
        require(any(sample["phase"] == state["phase"] and
                    sample["control"] == "COMPETITION_STRAIGHT_DEPARTURE" for sample in samples),
                "safe departure did not pass the normal raw-envelope policy")
        reports.append({"case": "spent_recovery_ordinary_departure",
                        "forward_displacement_m": state["x"]-before_departure,
                        "budget_not_reset": True})
        print("PASS: spent recovery still permits separately checked ordinary departure without a reset", flush=True)
        report = {"passed": True, "wall_seconds": time.monotonic()-started,
                  "scope": "actual grid controller and Sport gate, ideal synthetic terrain and kinematics at 1x",
                  "original_sport_publishers": node.count_publishers("/api/sport/request"), "cases": reports}
        (output / "report.json").write_text(json.dumps(report, indent=2)+"\n")
        print(json.dumps(report), flush=True)
    finally:
        route = None
        reset_pub.publish(Empty())
        (output / "trace.jsonl").write_text("".join(json.dumps(sample)+"\n" for sample in samples))
        for process in (planner, gate):
            process.terminate()
        for process in (planner, gate):
            try:
                process.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2.)
        log_planner.close()
        log_gate.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
