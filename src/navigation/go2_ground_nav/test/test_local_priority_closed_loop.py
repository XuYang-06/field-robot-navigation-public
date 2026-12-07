#!/usr/bin/env python3
"""Ideal kinematic, synthetic-raw closed loop of one production planner.

Usage: source the tested overlay, then run PLANNER OUTPUT_DIRECTORY. This test
uses private Fast DDS/domain 219 on localhost. No Sport gate or driver runs.
The static/live terrain deliberately contains ground only; a small box is
visible exclusively through correctly timestamped, sensor-frame raw returns.
"""
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import time
import traceback

os.environ.update(ROS_DOMAIN_ID="219", ROS_LOCALHOST_ONLY="1", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
for key in ("CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
    os.environ.pop(key, None)

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path as NavPath
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Header, String


def cloud(frame, points, stamp):
    names = ("x", "y", "z", "intensity", "time") if frame == "body" else ("x", "y", "z", "intensity")
    values = [tuple(point) + (0.,) for point in points] if frame == "body" else points
    return PointCloud2(header=Header(frame_id=frame, stamp=stamp), height=1, width=len(points),
        fields=[PointField(name=name, offset=index*4, datatype=PointField.FLOAT32, count=1)
                for index, name in enumerate(names)], is_bigendian=False,
        point_step=len(names)*4, row_step=len(points)*len(names)*4, is_dense=True,
        data=b"".join(struct.pack("<"+"f"*len(names), *point) for point in values))


def main():
    if len(sys.argv) != 3:
        raise SystemExit("usage: test_local_priority_closed_loop.py PLANNER OUTPUT_DIRECTORY")
    executable, output = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
    output.mkdir(parents=True, exist_ok=True)
    os.environ["ROS_LOG_DIR"] = str(output/"ros_logs")
    rclpy.init()
    node = rclpy.create_node("local_priority_ideal_kinematic_fixture")
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    reliable = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
    state = {"x": 0., "y": 0., "yaw": 0., "v": 0., "w": 0., "received": 0.,
             "control": "", "planner": ""}
    commands, statuses, trajectory, paths, subscriptions = [], [], [], [], []
    started = time.monotonic()
    def command(message):
        state.update(v=message.twist.linear.x, w=message.twist.angular.z, received=time.monotonic())
        commands.append({"at": time.monotonic()-started, "v": state["v"], "w": state["w"],
                         "x": state["x"], "y": state["y"], "yaw": state["yaw"]})
    def status(key, message):
        state[key] = message.data
        statuses.append({"at": time.monotonic()-started, "kind": key, "value": message.data})
    def path(message):
        paths.append({"at": time.monotonic()-started,
                      "points": [[p.pose.position.x, p.pose.position.y] for p in message.poses]})
    subscriptions.append(node.create_subscription(TwistStamped, "/go2_ground_nav/cmd_vel_raw", command, 20))
    subscriptions.append(node.create_subscription(NavPath, "/go2_ground_nav/path", path, 20))
    for key, topic in (("control", "/go2_ground_nav/control_status"), ("planner", "/go2_ground_nav/status")):
        subscriptions.append(node.create_subscription(String, topic,
            lambda message, key=key: status(key, message), 20))
    pubs = {
        "odom": node.create_publisher(Odometry, "/state_estimation", reliable),
        "raw": node.create_publisher(PointCloud2, "/utlidar/transformed_cloud", reliable),
        "terrain": node.create_publisher(PointCloud2, "/terrain_map", reliable),
        "static": node.create_publisher(PointCloud2, "/local_priority_loop/static_terrain", retained),
        "route": node.create_publisher(NavPath, "/local_priority_loop/global_path", retained),
        "ready": node.create_publisher(Bool, "/localization_ready", 10)}
    parameters = {
        "local_priority.enabled": "true", "competition.enabled": "true",
        "grid.precise_inflation": "true", "grid.inflation_radius": "0.25",
        "grid.resolution": "0.10", "grid.half_width": "4.0", "grid.minimum_ground_hits": "1",
        "grid.slope_filter_radius": "2", "control.allow_reverse": "true",
        "control.reverse_distance_limit": "1.0", "control.max_speed": "0.8",
        "control.max_yaw_rate": "1.0", "control.goal_tolerance": "0.25",
        "robot.sensor_offset_x": "0.22", "raw.forward_max_x": "1.24",
        "raw.forward_half_width": "0.24", "raw.turning_half_width": "0.28",
        "raw.turning_use_planning_radius": "true", "raw.obstacle_hold_seconds": "0.35",
        "raw.max_source_age": "0.5", "raw.reliable_qos": "true",
        "global_route.path_topic": "/local_priority_loop/global_path",
        "global_route.static_terrain_topic": "/local_priority_loop/static_terrain"}
    argv = [str(executable), "--ros-args", "-r", "__node:=local_priority_ideal_planner"]
    for key, value in parameters.items(): argv += ["-p", key+":="+value]
    log = (output/"planner.log").open("w")
    process = subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    ground = [(ix*.05, iy*.05, 0., 0.) for ix in range(-60, 101) for iy in range(-60, 61)]
    ground_data = b"".join(struct.pack("<ffff", *point) for point in ground)
    # A 20 x 24 cm box represented by dense perimeter returns at scan height.
    box = [(x, y, .5, .5) for x in (1., 1.2) for y in [i*.04 for i in range(-3, 4)]]
    box += [(x, y, .5, .5) for x in [1.+i*.04 for i in range(1, 5)] for y in (-.12, .12)]
    goal = (3., 0.)
    previous = time.monotonic()
    next_odom = next_raw = next_map = next_route = next_snapshot = next_progress = 0.
    minimum_clearance = float("inf")
    arrived_at = None
    failure = None
    passed = False
    def require(condition, message):
        if not condition: raise AssertionError(message+"; state="+repr(state))
    try:
        while time.monotonic()-started < 60.:
            now = time.monotonic()
            require(process.poll() is None, "planner exited; inspect log")
            dt, previous = min(.03, now-previous), now
            velocity, yaw_rate = (state["v"], state["w"]) if now-state["received"] < .35 else (0., 0.)
            yaw = state["yaw"]
            if abs(yaw_rate) < 1e-9:
                state["x"] += velocity*dt*math.cos(yaw)
                state["y"] += velocity*dt*math.sin(yaw)
            else:
                state["x"] += velocity/yaw_rate*(math.sin(yaw+yaw_rate*dt)-math.sin(yaw))
                state["y"] += velocity/yaw_rate*(math.cos(yaw)-math.cos(yaw+yaw_rate*dt))
            state["yaw"] = math.atan2(math.sin(yaw+yaw_rate*dt), math.cos(yaw+yaw_rate*dt))
            # Analytic distance to the actual box rectangle, then subtract the
            # same 25 cm planning-circle radius used by the candidate.
            dx = max(1.-state["x"], 0., state["x"]-1.2)
            dy = max(-.12-state["y"], 0., state["y"]-.12)
            clearance = math.hypot(dx, dy)-.25
            minimum_clearance = min(minimum_clearance, clearance)
            require(clearance >= -.025, "virtual robot crossed the box planning clearance")
            c, s = math.cos(state["yaw"]), math.sin(state["yaw"])
            stamp = node.get_clock().now().to_msg()
            published_odom = False
            def publish_odom():
                message = Odometry(header=Header(frame_id="map", stamp=stamp))
                message.pose.pose.position.x = state["x"]+.22*c
                message.pose.pose.position.y = state["y"]+.22*s
                message.pose.pose.position.z = .5
                message.pose.pose.orientation.z = math.sin(state["yaw"]/2.)
                message.pose.pose.orientation.w = math.cos(state["yaw"]/2.)
                pubs["odom"].publish(message)
            if now >= next_odom:
                publish_odom()
                published_odom = True
                pubs["ready"].publish(Bool(data=True))
                next_odom = now+.019
            if now >= next_raw:
                if not published_odom: publish_odom()
                points = [(c*(x-state["x"])+s*(y-state["y"])-.22,
                           -s*(x-state["x"])+c*(y-state["y"]), z-.5, intensity)
                          for x, y, z, intensity in box]
                pubs["raw"].publish(cloud("body", points, stamp))
                next_raw = now+.095
            if now >= next_map:
                message = cloud("map", [], stamp)
                message.width, message.row_step, message.data = len(ground), len(ground)*16, ground_data
                pubs["static"].publish(message)
                pubs["terrain"].publish(message)
                next_map = now+.19
            if now-started > 1.2 and now >= next_route:
                message = NavPath(header=Header(frame_id="map", stamp=stamp))
                count = max(1, int(math.ceil(math.hypot(goal[0]-state["x"], goal[1]-state["y"])/.08)))
                for index in range(count+1):
                    fraction = index/count
                    pose = PoseStamped(header=message.header)
                    pose.pose.position.x = state["x"]+(goal[0]-state["x"])*fraction
                    pose.pose.position.y = state["y"]+(goal[1]-state["y"])*fraction
                    pose.pose.position.z = .5
                    pose.pose.orientation.w = 1.
                    message.poses.append(pose)
                pubs["route"].publish(message)
                next_route = now+.195
            if now >= next_snapshot:
                trajectory.append({"at": now-started, **state, "clearance": clearance})
                next_snapshot = now+.05
            if now >= next_progress:
                require(node.count_publishers("/api/sport/request") == 0, "unexpected Sport publisher")
                print(json.dumps({"elapsed": round(now-started, 2), "x": round(state["x"], 3),
                    "y": round(state["y"], 3), "yaw": round(state["yaw"], 3),
                    "goal_distance": round(math.hypot(goal[0]-state["x"], goal[1]-state["y"]), 3),
                    "control": state["control"], "minimum_clearance": round(minimum_clearance, 3)}), flush=True)
                next_progress = now+5.
            distance = math.hypot(goal[0]-state["x"], goal[1]-state["y"])
            if distance <= .27:
                if arrived_at is None: arrived_at = now
                if now-arrived_at > .8 and abs(state["v"])+abs(state["w"]) < 1e-8:
                    passed = True
                    break
            rclpy.spin_once(node, timeout_sec=.003)
        require(passed, "60 second closed loop did not reach and stop at the goal")
        require(max(abs(sample["y"]) for sample in trajectory) > .3,
                "trajectory did not actually detour around the raw-only box")
    except Exception:
        failure = traceback.format_exc()
        print(failure, flush=True)
        passed = False
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try: process.wait(timeout=4.)
            except subprocess.TimeoutExpired:
                process.kill(); process.wait(timeout=2.)
        log.close()
        stop_episodes = sum(1 for old, new in zip(commands, commands[1:])
            if abs(old["v"])+abs(old["w"]) > 1e-7 and abs(new["v"])+abs(new["w"]) <= 1e-7)
        report = {"passed": passed, "failure": failure, "domain": 219, "localhost_only": True,
            "rmw": "rmw_fastrtps_cpp", "planner": str(executable), "parameters": parameters,
            "sport_gate_started": False, "sport_messages_published": False, "sensor_driver_started": False,
            "terrain_contains_box": False, "raw_brake_disabled": False, "goal": goal,
            "box_bounds": {"x": [1., 1.2], "y": [-.12, .12]}, "elapsed_s": time.monotonic()-started,
            "final": state, "goal_distance_m": math.hypot(goal[0]-state["x"], goal[1]-state["y"]),
            "minimum_box_planning_clearance_m": minimum_clearance,
            "maximum_abs_y_m": max((abs(sample["y"]) for sample in trajectory), default=0.),
            "stop_episodes": stop_episodes, "commands": commands, "statuses": statuses,
            "trajectory": trajectory, "paths": paths, "planner_exit_code": process.returncode}
        (output/"closed_loop_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False)+"\n")
        node.destroy_node(); rclpy.shutdown()
    print(json.dumps({key: report[key] for key in ("passed", "elapsed_s", "goal_distance_m",
        "minimum_box_planning_clearance_m", "maximum_abs_y_m", "stop_episodes")}), flush=True)
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
