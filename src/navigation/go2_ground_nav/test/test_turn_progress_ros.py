#!/usr/bin/env python3
"""Exercise clearing-turn progress through the real planner on private domain 220.

Usage: source the candidate overlay, then run this file PLANNER OUTPUT_DIRECTORY.
Only the planner and this synthetic fixture run. The fixture publishes fixed
odometry, terrain, raw returns, a private route and simulated gated feedback.
It never starts a sensor driver or Sport gate and never publishes Sport requests.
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

# Override the calling shell before loading ROS, including a shell configured
# for the actual robot. Every child inherits this same isolated environment.
TEST_DOMAIN_ID = os.environ.get("GO2_TEST_DOMAIN_ID", "220")
if TEST_DOMAIN_ID not in ("220", "221"):
    raise SystemExit("GO2_TEST_DOMAIN_ID must be private test domain 220 or 221")
os.environ.update(ROS_DOMAIN_ID=TEST_DOMAIN_ID, ROS_LOCALHOST_ONLY="1",
                  RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
for key in ("CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
    os.environ.pop(key, None)

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path as NavPath
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Header, String


FAILURE = "STOP_LOCAL_TURN_NO_PROGRESS"
FRONT = [(.68, 0., 0., .5), (.70, .01, 0., .5)]
# After the planner's +.22 m sensor offset these lie at (.39, -.25) and
# (.40, -.25): outside the .25 m occupied start, inside the raw turning box.
TURNING = [(.17, -.25, 0., .5), (.18, -.25, 0., .5)]


def cloud(frame, points, stamp):
    names = ("x", "y", "z", "intensity", "time") if frame == "body" else (
        "x", "y", "z", "intensity")
    values = [tuple(point) + (0.,) for point in points] if frame == "body" else points
    step = len(names) * 4
    return PointCloud2(header=Header(frame_id=frame, stamp=stamp), height=1,
        width=len(points), fields=[PointField(name=name, offset=i * 4,
        datatype=PointField.FLOAT32, count=1) for i, name in enumerate(names)],
        is_bigendian=False, point_step=step, row_step=len(points) * step,
        is_dense=True, data=b"".join(struct.pack("<" + "f" * len(names), *point)
                                    for point in values))


def main():
    if len(sys.argv) != 3:
        raise SystemExit("usage: test_turn_progress_ros.py PLANNER OUTPUT_DIRECTORY")
    executable = Path(sys.argv[1]).resolve()
    output = Path(sys.argv[2]).resolve()
    output.mkdir(parents=True, exist_ok=True)
    os.environ["ROS_LOG_DIR"] = str(output / "ros_logs")
    assert executable.is_file(), "planner candidate does not exist"
    assert os.environ["ROS_DOMAIN_ID"] in ("220", "221")
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    rclpy.init()
    node = rclpy.create_node("turn_progress_private_fixture")
    reliable = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    state = {"phase": "startup", "control": "", "planner": "", "latest_command": None}
    sensor = {"points": [], "goal": None, "feedback": "none"}
    commands, feedback, statuses, reports, subscriptions, failures = [], [], [], [], [], []
    started = time.monotonic()

    def receive_command(message):
        sample = {"at": time.monotonic(), "phase": state["phase"],
            "stamp": message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
            "v": message.twist.linear.x, "w": message.twist.angular.z,
            "frame": message.header.frame_id, "control": state["control"]}
        commands.append(sample)
        state["latest_command"] = sample

    def receive_status(key, message):
        state[key] = message.data
        statuses.append({"at": time.monotonic(), "phase": state["phase"],
                         "kind": key, "value": message.data})

    subscriptions.append(node.create_subscription(TwistStamped,
        "/go2_ground_nav/cmd_vel_raw", receive_command, 20))
    for key, topic in (("control", "/go2_ground_nav/control_status"),
                       ("planner", "/go2_ground_nav/status")):
        subscriptions.append(node.create_subscription(String, topic,
            lambda message, key=key: receive_status(key, message), 20))
    pubs = {
        "odom": node.create_publisher(Odometry, "/state_estimation", reliable),
        "terrain": node.create_publisher(PointCloud2, "/terrain_map", reliable),
        "static": node.create_publisher(PointCloud2, "/turn_progress_test/static_terrain", retained),
        "raw": node.create_publisher(PointCloud2, "/utlidar/transformed_cloud", reliable),
        "ready": node.create_publisher(Bool, "/localization_ready", 10),
        "route": node.create_publisher(NavPath, "/turn_progress_test/global_path", retained),
        "gated": node.create_publisher(TwistStamped, "/go2_ground_nav/cmd_vel_gated", reliable),
    }
    parameters = {
        "local_priority.enabled": "true", "competition.enabled": "true",
        "competition.recovery_enabled": "false",
        "grid.precise_inflation": "true", "grid.inflation_radius": "0.25",
        "grid.resolution": "0.10", "grid.half_width": "4.0",
        "grid.minimum_ground_hits": "1", "grid.slope_filter_radius": "2",
        "control.allow_reverse": "true", "control.reverse_distance_limit": "1.0",
        "control.max_speed": "0.8", "control.max_yaw_rate": "1.0",
        "control.goal_tolerance": "0.25", "robot.sensor_offset_x": "0.22",
        "raw.forward_max_x": "1.24", "raw.forward_half_width": "0.24",
        "raw.turning_half_width": "0.28", "raw.turning_use_planning_radius": "false",
        "raw.obstacle_hold_seconds": "0.35", "raw.max_source_age": "0.5",
        "raw.reliable_qos": "true",
        "global_route.path_topic": "/turn_progress_test/global_path",
        "global_route.static_terrain_topic": "/turn_progress_test/static_terrain",
    }
    argv = [str(executable), "--ros-args", "-r", "__node:=turn_progress_private_planner"]
    for key, value in parameters.items():
        argv.extend(["-p", key + ":=" + value])
    log = (output / "planner.log").open("w")
    process = subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    ground = [(ix * .05, iy * .05, 0., 0.)
              for ix in range(-78, 79) for iy in range(-58, 59)]
    ground_data = b"".join(struct.pack("<ffff", *point) for point in ground)
    next_odom = next_raw = next_terrain = next_route = next_feedback = next_graph = 0.

    def require(condition, reason):
        if not condition:
            snapshot = {key: value for key, value in state.items() if key != "latest_command"}
            raise AssertionError(reason + "; current=" + repr(snapshot) +
                                 "; recent_commands=" + repr(commands[-6:]))

    def route_message():
        message = NavPath(header=Header(frame_id="map", stamp=node.get_clock().now().to_msg()))
        if sensor["goal"] is not None:
            goal = sensor["goal"]
            count = max(1, int(math.ceil(math.hypot(*goal) / .08)))
            for index in range(count + 1):
                pose = PoseStamped(header=message.header)
                pose.pose.position.x = goal[0] * index / count
                pose.pose.position.y = goal[1] * index / count
                pose.pose.position.z = .5
                pose.pose.orientation.w = 1.
                message.poses.append(pose)
        return message

    def tick():
        nonlocal next_odom, next_raw, next_terrain, next_route, next_feedback, next_graph
        now = time.monotonic()
        require(now - started < 40., "integration test exceeded its private runtime limit")
        require(process.poll() is None, "candidate exited; inspect planner.log")
        stamp = node.get_clock().now().to_msg()
        odom_sent = False
        if now >= next_odom:
            odom = Odometry(header=Header(frame_id="map", stamp=stamp))
            odom.pose.pose.position.x = .22
            odom.pose.pose.position.z = .5
            odom.pose.pose.orientation.w = 1.
            pubs["odom"].publish(odom)
            pubs["ready"].publish(Bool(data=True))
            next_odom = now + .019
            odom_sent = True
        if now >= next_raw:
            # Match raw and odometry timestamps exactly so only the progress
            # guard, rather than obstacle/pose synchronization, is under test.
            if not odom_sent:
                odom = Odometry(header=Header(frame_id="map", stamp=stamp))
                odom.pose.pose.position.x = .22
                odom.pose.pose.position.z = .5
                odom.pose.pose.orientation.w = 1.
                pubs["odom"].publish(odom)
            points = sensor["points"] or [(2., 2., -.6, 0.)]
            pubs["raw"].publish(cloud("body", points, stamp))
            next_raw = now + .095
        if now >= next_terrain:
            message = cloud("map", [], stamp)
            message.width = len(ground)
            message.row_step = len(ground) * 16
            message.data = ground_data
            pubs["terrain"].publish(message)
            pubs["static"].publish(message)
            next_terrain = now + .19
        if sensor["goal"] is not None and now >= next_route:
            pubs["route"].publish(route_message())
            next_route = now + .195
        if now >= next_feedback:
            mode = sensor["feedback"]
            if mode != "none":
                message = TwistStamped(header=Header(frame_id="vehicle", stamp=stamp))
                previous = state["latest_command"]
                # This mimics forwarding the final planner output, not a
                # synthetic fixed yaw that could continue after a planner stop.
                if (mode == "follow" and previous is not None and
                        previous["frame"] == "vehicle" and now - previous["at"] <= .2):
                    message.twist.linear.x = previous["v"]
                    message.twist.angular.z = previous["w"]
                pubs["gated"].publish(message)
                feedback.append({"at": now, "phase": state["phase"], "mode": mode,
                    "stamp": stamp.sec + stamp.nanosec * 1e-9,
                    "v": message.twist.linear.x, "w": message.twist.angular.z})
            next_feedback = now + .019
        if now >= next_graph:
            require(node.count_publishers("/api/sport/request") == 0,
                    "unexpected Sport publisher in the private test domain")
            next_graph = now + .25
        rclpy.spin_once(node, timeout_sec=.003)

    def spin(duration):
        until = time.monotonic() + duration
        while time.monotonic() < until:
            tick()

    def until(predicate, timeout, reason):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            tick()
        require(predicate(), reason)

    def phase(name):
        state["phase"] = name
        return time.monotonic()

    def recent(since):
        return [sample for sample in commands if sample["at"] >= since]

    def failed_since(since):
        return [sample for sample in statuses if sample["at"] >= since and
                sample["kind"] == "control" and sample["value"] == FAILURE]

    def require_turning(since, label):
        values = recent(since)
        require(len(values) >= 3, label + " produced too few planner samples")
        require(all(abs(sample["v"]) < 1e-8 for sample in values),
                label + " incorrectly permitted forward travel through the raw obstacle")
        require(any(abs(sample["w"]) > .1 for sample in values),
                label + " did not exercise the clearing-turn branch")
        require(not failed_since(since), label + " consumed unexecuted turning time")
        return values

    def record(case, **values):
        result = {"case": case, "passed": True, **values}
        reports.append(result)
        print(json.dumps(result), flush=True)

    passed = False
    try:
        spin(1.3)
        sensor["goal"] = (3., 0.)
        sensor["points"] = list(FRONT)
        since = phase("missing_gate_feedback")
        spin(3.2)
        values = require_turning(since + .65, "missing gate feedback")
        require(not feedback, "no-feedback phase unexpectedly published gated output")
        record("missing_feedback_does_not_spend_turn_budget", seconds=3.2,
               planner_turn_samples=sum(abs(sample["w"]) > .1 for sample in values))

        sensor["feedback"] = "zero"
        since = phase("gate_suppresses_turn")
        spin(2.7)
        values = require_turning(since + .15, "zero gate feedback")
        zeros = [sample for sample in feedback if sample["at"] >= since]
        require(len(zeros) > 50 and all(abs(sample["w"]) < 1e-8 for sample in zeros),
                "zero-feedback phase did not model a stopped gate")
        record("zero_feedback_does_not_spend_turn_budget", seconds=2.7,
               gate_zero_samples=len(zeros), planner_samples=len(values))

        sensor["feedback"] = "follow"
        sensor["points"] = list(FRONT + TURNING)
        next_raw = 0.
        since = phase("raw_turning_veto")
        forwarding_started = since
        spin(2.7)
        stopped = recent(since + .35)
        require(len(stopped) > 15 and all(abs(sample["v"]) + abs(sample["w"]) < 1e-8
                                        for sample in stopped),
                "raw turning veto failed to stop both final command axes")
        require(not failed_since(since), "raw-veto waiting time falsely tripped the progress guard")
        record("raw_turning_veto_does_not_spend_turn_budget", seconds=2.7,
               zero_command_samples=len(stopped))

        sensor["points"] = list(FRONT)
        next_raw = 0.
        since = phase("raw_veto_clears_short_turn")
        until(lambda: any(abs(sample["w"]) > .1 for sample in recent(since)), 1.7,
              "no turn resumed after the raw turning veto and hold expired")
        first_turn = next(sample["at"] for sample in recent(since) if abs(sample["w"]) > .1)
        spin(.4)
        values = require_turning(first_turn, "short effective turn after a long raw veto")
        require(not failed_since(since), "only .4 seconds of resumed turn falsely exhausted two seconds")
        record("long_zero_wait_then_short_turn_does_not_fail",
               resumed_turn_seconds=time.monotonic() - first_turn,
               wait_before_resumed_turn_seconds=first_turn - since,
               planner_samples=len(values))

        # Keep the body fixed and forward raw brake asserted, while forwarding
        # the real filtered yaw at 50 Hz. Same-goal route heartbeats continue.
        since = phase("actual_turn_without_odometry_progress")
        until(lambda: bool(failed_since(since)), 3.5,
              "sustained nonzero gated turning at a fixed pose never exhausted the turn budget")
        failed_at = failed_since(since)[0]["at"]
        forwarded = [sample for sample in feedback
                     if forwarding_started <= sample["at"] <= failed_at]
        equivalent_seconds = sum((b["at"] - a["at"]) * min(1., abs(a["w"]) / .35)
            for a, b in zip(forwarded, forwarded[1:])
            if 0. < b["at"] - a["at"] <= .2)
        require(equivalent_seconds >= 1.8,
                "no-progress failure occurred before a meaningful final turn budget was forwarded")
        record("sustained_forwarded_turn_without_progress_fails",
               forwarded_equivalent_seconds=equivalent_seconds,
               seconds_after_short_turn_phase=failed_at - since)

        since = phase("failure_remains_latched")
        spin(2.7)
        stopped = recent(since + .2)
        require(len(stopped) > 15 and all(abs(sample["v"]) + abs(sample["w"]) < 1e-8
                                        for sample in stopped),
                "zero feedback or same-goal heartbeats cleared the failed-turn latch")
        require(state["control"] == FAILURE, "failed-turn diagnosis did not remain observable")
        record("failed_turn_stays_stopped_on_same_goal", seconds=2.7,
               zero_command_samples=len(stopped))

        since = phase("same_goal_route_withdrawal_and_restore")
        saved_goal = sensor["goal"]
        sensor["goal"] = None
        pubs["route"].publish(route_message())
        spin(.35)
        sensor["goal"] = saved_goal
        next_route = 0.
        spin(.8)
        stopped = recent(since + .2)
        require(len(stopped) >= 8 and all(abs(sample["v"]) + abs(sample["w"]) < 1e-8
                                        for sample in stopped),
                "temporary empty route and same-goal restore cleared the failed-turn latch")
        require(state["control"] == FAILURE, "same-goal route restore hid the failed-turn latch")
        record("same_goal_route_restore_does_not_renew_failed_budget", zero_command_samples=len(stopped))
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
        report = {"passed": passed, "domain": int(TEST_DOMAIN_ID), "localhost_only": True,
            "rmw": "rmw_fastrtps_cpp", "planner": str(executable), "parameters": parameters,
            "sport_gate_started": False, "sport_messages_published": False,
            "sensor_driver_started": False,
            "synthetic_robot_pose": "fixed body origin/yaw=0; sensor x=.22 z=.5",
            "feedback_source": "synthetic stopped gate or forwarded final planner command",
            "seconds": time.monotonic() - started, "cases": reports, "failures": failures,
            "commands": commands, "gated_feedback": feedback, "statuses": statuses,
            "planner_exit_code": process.returncode}
        (output / "turn_progress_ros_report.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False) + "\n")
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps({"passed": passed, "cases_passed": len(reports),
                      "report": str(output / "turn_progress_ros_report.json")}), flush=True)
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
