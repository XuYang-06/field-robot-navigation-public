#!/usr/bin/env python3
"""Private localhost/domain-218 regression of the production local planner.

Usage: source the tested overlay, then run this file PLANNER OUTPUT_DIRECTORY.
Only the planner and a synthetic sensor/route fixture are created. No driver,
Sport gate, Sport messages, actual robot pose or actual robot goal is used.
The fixed synthetic robot pose isolates command continuity and local rerouting.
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

os.environ.update(ROS_DOMAIN_ID="218", ROS_LOCALHOST_ONLY="1",
                  RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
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
    point_step = len(names) * 4
    values = [tuple(point) + (0.,) for point in points] if frame == "body" else points
    return PointCloud2(header=Header(frame_id=frame, stamp=stamp), height=1, width=len(points),
        fields=[PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                for i, name in enumerate(names)],
        is_bigendian=False, point_step=point_step, row_step=len(points) * point_step, is_dense=True,
        data=b"".join(struct.pack("<" + "f" * len(names), *point) for point in values))


def main():
    if len(sys.argv) != 3:
        raise SystemExit("usage: test_local_priority_ros.py PLANNER OUTPUT_DIRECTORY")
    executable = Path(sys.argv[1]).resolve()
    output = Path(sys.argv[2]).resolve()
    output.mkdir(parents=True, exist_ok=True)
    os.environ["ROS_LOG_DIR"] = str(output / "ros_logs")
    assert executable.is_file(), "planner candidate does not exist"
    rclpy.init()
    node = rclpy.create_node("local_priority_private_fixture")
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    reliable = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
    state = {"phase": "startup", "control": "", "planner": ""}
    commands, statuses, paths, reports, subscriptions = [], [], [], [], []
    started = time.monotonic()

    def receive_command(message):
        commands.append({"at": time.monotonic(), "phase": state["phase"],
            "stamp": message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
            "v": message.twist.linear.x, "w": message.twist.angular.z,
            "control": state["control"]})

    def receive_status(key, message):
        state[key] = message.data
        statuses.append({"at": time.monotonic(), "phase": state["phase"],
                         "kind": key, "value": message.data})

    def receive_path(message):
        paths.append({"at": time.monotonic(), "phase": state["phase"],
                      "points": [[pose.pose.position.x, pose.pose.position.y]
                                 for pose in message.poses]})

    subscriptions.append(node.create_subscription(TwistStamped, "/go2_ground_nav/cmd_vel_raw",
                                                  receive_command, 20))
    subscriptions.append(node.create_subscription(NavPath, "/go2_ground_nav/path", receive_path, 20))
    for key, topic in (("control", "/go2_ground_nav/control_status"),
                       ("planner", "/go2_ground_nav/status")):
        subscriptions.append(node.create_subscription(String, topic,
            lambda message, key=key: receive_status(key, message), 20))
    pubs = {
        "odom": node.create_publisher(Odometry, "/state_estimation", reliable),
        "terrain": node.create_publisher(PointCloud2, "/terrain_map", reliable),
        "static": node.create_publisher(PointCloud2, "/local_priority_test/static_terrain", retained),
        "raw": node.create_publisher(PointCloud2, "/utlidar/transformed_cloud", reliable),
        "ready": node.create_publisher(Bool, "/localization_ready", 10),
        "route": node.create_publisher(NavPath, "/local_priority_test/global_path", retained),
    }
    parameters = {
        "local_priority.enabled": "true", "competition.enabled": "true",
        "grid.precise_inflation": "true", "grid.inflation_radius": "0.25",
        "grid.resolution": "0.10", "grid.half_width": "4.0",
        "grid.minimum_ground_hits": "1", "grid.slope_filter_radius": "2",
        "control.allow_reverse": "true", "control.reverse_distance_limit": "1.0",
        "control.max_speed": "0.8", "control.max_yaw_rate": "1.0",
        "control.goal_tolerance": "0.25", "robot.sensor_offset_x": "0.22",
        "raw.forward_max_x": "1.24", "raw.forward_half_width": "0.24",
        "raw.turning_half_width": "0.28", "raw.turning_use_planning_radius": "true",
        "raw.obstacle_hold_seconds": "0.35", "raw.max_source_age": "0.5",
        "raw.reliable_qos": "true",
        "global_route.path_topic": "/local_priority_test/global_path",
        "global_route.static_terrain_topic": "/local_priority_test/static_terrain",
    }
    command = [str(executable), "--ros-args", "-r", "__node:=local_priority_private_planner"]
    for key, value in parameters.items():
        command.extend(["-p", key + ":=" + value])
    log = (output / "planner.log").open("w")
    process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    ground = [(ix * .05, iy * .05, 0., 0.) for ix in range(-78, 79) for iy in range(-58, 59)]
    ground_data = b"".join(struct.pack("<ffff", *point) for point in ground)
    sensor = {"raw": True, "points": [], "goal": None, "wobble": False,
              "route_enabled": True, "last_raw": 0., "route_count": 0,
              "force_empty": False, "raw_schema": None}
    next_odom = next_raw = next_terrain = next_route = next_graph = 0.
    failures = []

    def require(condition, message):
        if not condition:
            raise AssertionError(message + "; current=" + repr(state) +
                                 "; recent_commands=" + repr(commands[-4:]))

    def record(result):
        reports.append(result)
        print(json.dumps(result), flush=True)

    def route_message(goal, wobble=0.):
        message = NavPath(header=Header(frame_id="map", stamp=node.get_clock().now().to_msg()))
        if goal is None:
            return message
        count = max(1, int(math.ceil(math.hypot(*goal) / .08)))
        for index in range(count + 1):
            fraction = index / count
            pose = PoseStamped(header=message.header)
            # The final goal is identical for every guidance heartbeat.
            pose.pose.position.x = goal[0] * fraction
            pose.pose.position.y = goal[1] * fraction + wobble * math.sin(math.pi * fraction)
            pose.pose.position.z = .5
            pose.pose.orientation.w = 1.
            message.poses.append(pose)
        return message

    def publish_route():
        wobble = (.12 if sensor["route_count"] % 2 == 0 else -.12) if sensor["wobble"] else 0.
        pubs["route"].publish(route_message(sensor["goal"], wobble))
        sensor["route_count"] += 1

    def tick():
        nonlocal next_odom, next_raw, next_terrain, next_route, next_graph
        now = time.monotonic()
        require(now - started < 55., "integration test exceeded its time limit")
        require(process.poll() is None, "candidate exited; inspect planner.log")
        stamp = node.get_clock().now().to_msg()
        published_odom = False
        if now >= next_odom:
            odom = Odometry(header=Header(frame_id="map", stamp=stamp))
            odom.pose.pose.position.x = .22
            odom.pose.pose.position.z = .5
            odom.pose.pose.orientation.w = 1.
            pubs["odom"].publish(odom)
            published_odom = True
            pubs["ready"].publish(Bool(data=True))
            next_odom = now + .019
        if sensor["raw"] and now >= next_raw:
            # Use exactly the same timestamp as this cycle's odometry. A valid
            # clear scene has an out-of-ROI sentinel, never an empty buffer.
            odom = Odometry(header=Header(frame_id="map", stamp=stamp))
            odom.pose.pose.position.x = .22
            odom.pose.pose.position.z = .5
            odom.pose.pose.orientation.w = 1.
            if not published_odom:
                pubs["odom"].publish(odom)
            raw_points = [] if sensor["force_empty"] else (
                sensor["points"] or [(2., 2., -.6, 0.)])
            raw_message = cloud("body", raw_points, stamp)
            schema = sensor["raw_schema"]
            if schema == "missing_time":
                raw_message.fields = [field for field in raw_message.fields if field.name != "time"]
            elif schema == "time_wrong_type":
                raw_message.fields[-1].datatype = PointField.UINT32
            elif schema == "time_offset_overflow":
                raw_message.fields[-1].offset = raw_message.point_step
            elif schema == "truncated_data":
                raw_message.data = bytes(raw_message.data[:-1])
            elif schema == "zero_row_step":
                raw_message.row_step = 0
            elif schema in ("time_nan", "time_negative"):
                data = bytearray(raw_message.data)
                struct.pack_into("<f", data, 16, float("nan") if schema == "time_nan" else -1.)
                raw_message.data = bytes(data)
            pubs["raw"].publish(raw_message)
            sensor["last_raw"] = now
            next_raw = now + .095
        if now >= next_terrain:
            message = cloud("map", [], stamp)
            message.width = len(ground)
            message.row_step = len(ground) * 16
            message.data = ground_data
            pubs["static"].publish(message)
            pubs["terrain"].publish(message)
            next_terrain = now + .19
        if sensor["route_enabled"] and sensor["goal"] is not None and now >= next_route:
            publish_route()
            next_route = now + .195
        if now >= next_graph:
            require(node.count_publishers("/api/sport/request") == 0,
                    "unexpected Sport publisher in the private test domain")
            next_graph = now + .5
        rclpy.spin_once(node, timeout_sec=.003)

    def spin(duration):
        until = time.monotonic() + duration
        while time.monotonic() < until:
            tick()

    def phase(name):
        state["phase"] = name
        return time.monotonic()

    def recent(since):
        return [sample for sample in commands if sample["at"] >= since]

    def require_moving(since, label):
        values = recent(since)
        require(len(values) >= 3 and any(sample["v"] > .05 for sample in values), label)
        return values

    def require_zero(since, label, linear_only=False):
        values = recent(since)
        require(len(values) >= 2 and all(abs(sample["v"]) < 1e-8 and
            (linear_only or abs(sample["w"]) < 1e-8) for sample in values), label)
        return values

    def step_bounds(values, label):
        checked = 0
        for previous, current in zip(values, values[1:]):
            # A zero safety output may deliberately exceed deceleration bounds.
            if abs(current["v"]) + abs(current["w"]) < 1e-9:
                continue
            require(abs(current["v"] - previous["v"]) <= .060001 and
                    abs(current["w"] - previous["w"]) <= .150001,
                    label + " exceeded normal acceleration bounds")
            checked += 1
        require(checked >= 4, label + " had too few continuous samples")
        return checked

    def restore_clear(label):
        nonlocal next_raw
        sensor["points"] = []
        sensor["raw"] = True
        sensor["force_empty"] = False
        sensor["raw_schema"] = None
        next_raw = 0.
        since = phase(label)
        spin(1.15)
        values = require_moving(since + .65, label + " did not recover after hold expiry")
        return values

    passed = False
    try:
        spin(1.3)
        sensor["goal"] = (3., 0.)
        sensor["wobble"] = True
        spin(1.2)
        since = phase("same_goal_5hz_route_wobble")
        spin(2.2)
        values = require_moving(since, "route wobble produced no forward tracking")
        require(all(sample["v"] > .01 for sample in values),
                "same-goal route wobble interrupted otherwise clear forward motion")
        require(not any(sample["at"] >= since and "STOP_NO_FRESH_PATH" in sample["value"]
                        for sample in statuses), "same-goal route update cleared the fresh local path")
        checked = step_bounds(values, "same-goal route wobble")
        record({"case": "same_goal_route_wobble", "passed": True,
                        "motion_samples": len(values), "acceleration_steps_checked": checked,
                        "guidance_amplitude_m": .12, "guidance_hz": 5.})

        sensor["wobble"] = False
        spin(.4)
        since = phase("forward_raw_detour")
        sensor["points"] = [(.68, 0., 0., .5), (.70, .01, 0., .5)]
        next_raw = 0.
        spin(.9)
        values = require_zero(since + .20, "forward raw obstacle left linear motion", True)
        detours = [sample for sample in paths if sample["at"] >= since + .2 and sample["points"]]
        require(detours and any(max(abs(y) for x, y in sample["points"]) > .20
                               for sample in detours),
                "confirmed forward raw obstacle did not produce a local detour")
        require(any(abs(sample["w"]) > .01 for sample in values),
                "clear turning envelope did not permit turning toward the local detour")
        record({"case": "forward_raw_detour", "passed": True,
            "maximum_detour_y_m": max(abs(y) for sample in detours for x, y in sample["points"]),
            "brake_deadline_s": .20, "samples": len(values)})
        clear_at = phase("obstacle_hold")
        sensor["points"] = []
        next_raw = 0.
        spin(.26)
        require_zero(clear_at + .05, "forward hold latch released too early", True)
        restore_clear("forward_clear_recovery")

        since = phase("near_body_raw_stop")
        sensor["points"] = [(-.30, .08, 0., .5), (-.31, .09, 0., .5)]
        next_raw = 0.
        spin(.6)
        require_zero(since + .20, "near-body raw evidence failed to stop both axes immediately")
        record({"case": "near_body_raw_stop", "passed": True, "brake_deadline_s": .20})
        restore_clear("near_body_clear_recovery")

        since = phase("raw_source_dropout")
        sensor["raw"] = False
        last_raw = sensor["last_raw"]
        spin(.9)
        require_zero(last_raw + .65, "stale raw source retained motion after freshness deadline")
        require(any(sample["at"] >= since and "STOP_RAW_SCAN_STALE" in sample["value"]
                    for sample in statuses), "raw source dropout was not diagnosed")
        record({"case": "raw_source_dropout", "passed": True,
                        "deadline_after_last_raw_s": .65})
        before_recovery = len(commands)
        restore_clear("raw_source_recovery")
        first_motion = next(sample for sample in commands[before_recovery:] if abs(sample["v"]) > 1e-8)
        require(abs(first_motion["v"]) <= .060001 and abs(first_motion["w"]) <= .150001,
                "raw recovery resumed a stored pre-stop velocity")

        since = phase("true_empty_raw_schema_stop")
        sensor["force_empty"] = True
        next_raw = 0.
        spin(.4)
        require_zero(since + .13, "empty raw buffer was mistaken for a valid clear observation")
        require(any(sample["at"] >= since and "STOP_LOCAL_OBSTACLE_SYNC" in sample["value"]
                    for sample in statuses), "invalid empty raw schema was not diagnosed")
        record({"case": "true_empty_raw_schema_stop", "passed": True})
        restore_clear("valid_raw_schema_recovery")

        for schema in ("missing_time", "time_wrong_type", "time_offset_overflow",
                       "truncated_data", "zero_row_step", "time_nan", "time_negative"):
            since = phase("invalid_schema_" + schema)
            sensor["raw_schema"] = schema
            sensor["points"] = [(.68, 0., 0., .5), (.70, .01, 0., .5)]
            next_raw = 0.
            spin(.45)
            require_zero(since + .13, schema + " did not fail closed before retaining any motion")
            require(any(sample["at"] >= since and "STOP_LOCAL_OBSTACLE_SYNC" in sample["value"]
                        for sample in statuses), schema + " was not diagnosed as a local obstacle sync failure")
            record({"case": "invalid_raw_schema_" + schema, "passed": True})
            restore_clear("schema_recovery_" + schema)

        # Publish just after a local plan so a genuinely new goal must revoke
        # old tracking before the next 200 ms replan, rather than rely on luck.
        until = time.monotonic() + .5
        observed_paths = len(paths)
        while len(paths) == observed_paths and time.monotonic() < until:
            tick()
        spin(.025)
        sensor["goal"] = (0., 3.)
        sensor["route_enabled"] = False
        since = phase("new_goal_revokes_old_path")
        publish_route()
        spin(.55)
        values = recent(since + .13)
        require(values and all(abs(sample["v"]) < 1e-8 for sample in values),
                "new lateral goal reused old forward tracking")
        require(any(sample["w"] > .01 for sample in values),
                "new lateral goal did not obtain a fresh local turning command")
        require(any(sample["at"] >= since and sample["points"] and
                    sample["points"][-1][1] > 1.5 for sample in paths),
                "new goal did not replace the local path endpoint")
        record({"case": "new_goal_revokes_old_path", "passed": True})

        since = phase("empty_route_cancels")
        pubs["route"].publish(route_message(None))
        spin(.5)
        require_zero(since + .13, "empty global route retained old translation or rotation")
        record({"case": "empty_route_cancels", "passed": True})
        sensor["goal"] = (3., 0.)
        sensor["route_enabled"] = True
        since = phase("new_goal_after_cancel")
        publish_route()
        spin(.8)
        values = require_moving(since + .4, "new goal failed to restart after cancellation")
        require(all(abs(sample["w"]) < .15 for sample in values),
                "new forward goal reused the canceled turn")
        record({"case": "new_goal_after_cancel", "passed": True})
        passed = True
    except Exception:
        failures.append(traceback.format_exc())
        print(failures[-1], flush=True)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=4.)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2.)
        log.close()
        report = {"passed": passed, "domain": 218, "localhost_only": True,
            "rmw": "rmw_fastrtps_cpp", "planner": str(executable), "parameters": parameters,
            "sport_gate_started": False, "sport_messages_published": False,
            "sensor_driver_started": False, "synthetic_robot_pose": "fixed body origin; sensor x=.22 z=.5",
            "seconds": time.monotonic() - started, "cases": reports, "failures": failures,
            "commands": commands, "statuses": statuses, "paths": paths,
            "planner_exit_code": process.returncode}
        (output / "local_priority_ros_report.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False) + "\n")
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps({"passed": passed, "cases_passed": len(reports),
                      "report": str(output / "local_priority_ros_report.json")}), flush=True)
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
