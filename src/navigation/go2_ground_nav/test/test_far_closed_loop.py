#!/usr/bin/env python3
"""Actual FAR -> local grid -> fake Sport -> interactive simulator regression.

Creates fresh synthetic PCD scenes, then launches the real isolated FAR RViz
simulation headlessly. Arrival requires measured body displacement and final
position plus sustained zero Sport commands; status text alone never passes.
No replacement path or velocity is published by the test.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--install", type=Path, required=True)
parser.add_argument("--output", type=Path, required=True)
parser.add_argument("--cases", default="detour,corridor_60cm,dynamic_detour,near_front_recovery")
parser.add_argument("--timeout", type=float, default=65.)
parser.add_argument("--domain", type=int, choices=[188, 191], default=191)
args = parser.parse_args()
os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
for key in ("CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
    os.environ.pop(key, None)

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path as NavPath
from std_msgs.msg import Bool, String
from unitree_api.msg import Request


def box_points(box):
    x0, x1, y0, y1 = box
    # Same ASCII XYZI representation as test_navigation_closed_loop.py, with
    # <=5cm face spacing also for long corridor walls (no artificial holes).
    for axis in (0, 1):
        start, end = (x0, x1) if axis == 0 else (y0, y1)
        count = max(1, math.ceil((end-start)/.05))
        for i in range(count+1):
            value = start+(end-start)*i/count
            for boundary in ((y0, y1) if axis == 0 else (x0, x1)):
                x, y = (value, boundary) if axis == 0 else (boundary, value)
                for z in (.35, .4, .45, .5, .55, .6, .65):
                    yield x, y, z, z


def clearance(x, y, boxes):
    return min((math.hypot(max(box[0]-x, 0., x-box[1]), max(box[2]-y, 0., y-box[3]))
                for box in boxes), default=math.inf)


def run_case(name):
    if name not in ("detour", "corridor_60cm", "dynamic_detour", "near_front_recovery"):
        raise ValueError("unknown case " + name)
    directory = args.output.resolve()/name
    directory.mkdir(parents=True, exist_ok=False)
    boxes = [(1.10, 1.70, -.40, .40)] if name == "detour" else []
    if name == "corridor_60cm":
        boxes = [(-.8, 3.6, .30, .50), (-.8, 3.6, -.50, -.30)]
    points = [(i*.075, j*.075, 0., 0.) for i in range(-20, 65) for j in range(-30, 31)]
    points.extend(point for box in boxes for point in box_points(box))
    pcd = directory/"synthetic_map.pcd"
    with pcd.open("w") as stream:
        stream.write("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
                     "TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\nPOINTS %d\nDATA ascii\n" %
                     (len(points), len(points)))
        for point in points:
            stream.write("%.5f %.5f %.5f %.5f\n" % point)
    hashes = {}
    for package, relative in (
            ("far_planner", "lib/far_planner/far_planner"),
            ("go2_ground_nav", "lib/go2_ground_nav/go2_grid_planner"),
            ("far_planner", "share/far_planner/config/pcd_interactive_sim.yaml")):
        artifact = args.install.resolve()/package/relative
        hashes[str(artifact)] = hashlib.sha256(artifact.read_bytes()).hexdigest()

    node = rclpy.create_node("far_closed_loop_"+name)
    messages, subscriptions, events, trace, route_samples = {}, [], [], [], []
    counters = {"old_astar_nonempty": 0, "far_nonempty": 0, "sport_moves": 0,
                "sport_reverse_requests": 0}
    latest_request = {"vx": 0., "vy": 0., "wz": 0., "time": 0.}
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def path_received(message):
        messages["route"] = message
        if message.poses:
            counters["far_nonempty"] += 1
            route_samples.append({"t": time.monotonic(), "points":
                [[pose.pose.position.x, pose.pose.position.y] for pose in message.poses]})

    def sport(message):
        latest_request.update(vx=0., vy=0., wz=0., time=time.monotonic())
        if message.header.identity.api_id == 1008:
            value = json.loads(message.parameter)
            latest_request.update(vx=float(value["x"]), vy=float(value["y"]), wz=float(value["z"]))
            counters["sport_moves"] += 1
            if latest_request["vx"] < -1e-4:
                counters["sport_reverse_requests"] += 1

    def old_route(message):
        if message.poses:
            counters["old_astar_nonempty"] += 1

    for key, topic, typ, qos in (
            ("odom", "/state_estimation", Odometry, qos_profile_sensor_data),
            ("ready", "/localization_ready", Bool, 10),
            ("far", "/far_planner/status", String, 10),
            ("planner", "/go2_ground_nav/status", String, 10),
            ("control", "/go2_ground_nav/control_status", String, 10),
            ("gate", "/go2_ground_nav/gate_status", String, 10),
            ("click", "/go2_ground_nav/goal_click_status", String, retained),
            ("objects", "/simulation/obstacles/status", String, retained)):
        subscriptions.append(node.create_subscription(typ, topic,
            lambda message, key=key: messages.update({key: message}), qos))
    subscriptions.append(node.create_subscription(NavPath, "/far_planner/global_path", path_received, retained))
    subscriptions.append(node.create_subscription(NavPath, "/far_pcd_terrain_adapter/global_guide_path",
                                                   old_route, retained))
    subscriptions.append(node.create_subscription(Request, "/simulation_only/sport_request", sport, 10))
    pose_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    goal_pub = node.create_publisher(PointStamped, "/go2_ground_nav/clicked_goal", 10)
    obstacle_pub = node.create_publisher(PointStamped, "/simulation/obstacles/add", 10)
    log = (directory/"launch.log").open("w")
    environment = dict(os.environ, ROS_LOG_DIR=str(directory/"ros_logs"))
    command = ["ros2", "launch", "vehicle_simulator", "pcd_far_navigation_interactive_sim.launch.py",
               "start_rviz:=false", "pcd_path:="+str(pcd), "ground_z:=0.0", "simulation_speed:=3.0",
               "output_directory:="+str(directory/"simulator")]
    (directory/"command.json").write_text(json.dumps(command, indent=2)+"\n")
    # No broad process killing: own one process group per isolated test case.
    process = subprocess.Popen(command, env=environment, stdout=log, stderr=subprocess.STDOUT,
                               start_new_session=True)
    started = time.monotonic()
    dynamic_added = False
    report = {}

    def spin(seconds):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            if process.poll() is not None:
                raise RuntimeError("simulation exited; inspect " + str(directory/"launch.log"))
            rclpy.spin_once(node, timeout_sec=.02)
            if node.count_publishers("/api/sport/request"):
                raise RuntimeError("original Sport publisher appeared")

    def status(key):
        return messages.get(key, String()).data

    def body():
        pose = messages["odom"].pose.pose
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        return pose.position.x-.22*math.cos(yaw), pose.position.y-.22*math.sin(yaw), yaw

    try:
        until = time.monotonic()+10.
        while "odom" not in messages or "objects" not in messages or not status("far"):
            spin(.1)
            if time.monotonic() > until:
                raise RuntimeError("FAR/simulator did not initialize")
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = "map"
        pose.pose.pose.orientation.w = 1.
        pose_pub.publish(pose)
        spin(1.8)
        assert messages["ready"].data, "initial pose did not become ready"
        goal = PointStamped()
        goal.header.frame_id = "map"
        goal.point.x, goal.point.y = 3., 0.
        goal_pub.publish(goal)
        navigation_started = time.monotonic()
        zero_since = None
        last_report = 0.
        reached = False
        while time.monotonic()-navigation_started < args.timeout:
            spin(.05)
            now = time.monotonic()
            x, y, yaw = body()
            if name in ("dynamic_detour", "near_front_recovery") and not dynamic_added and x > .30:
                added = PointStamped()
                added.header.frame_id = "map"
                added.point.x, added.point.y = ((x+.56, y) if name == "near_front_recovery"
                                               else (1.5, 0.))
                obstacle_pub.publish(added)
                dynamic_added = True
                boxes.append((added.point.x-.20, added.point.x+.20,
                              added.point.y-.20, added.point.y+.20))
                events.append({"type": "added_obstacle_in_motion", "t": now-started,
                               "body": [x, y], "box": boxes[-1]})
            distance = math.hypot(3.-x, y)
            minimum = clearance(x, y, boxes)
            sample = {"t": now-started, "x": x, "y": y, "yaw": yaw,
                      "goal_distance": distance, "clearance": minimum if math.isfinite(minimum) else None,
                      "far": status("far"), "planner": status("planner"), "control": status("control"),
                      "vx": latest_request["vx"], "wz": latest_request["wz"]}
            trace.append(sample)
            stopped = (now-latest_request["time"] < .4 and
                       abs(latest_request["vx"])+abs(latest_request["vy"])+abs(latest_request["wz"]) < 1e-6)
            if distance <= .30 and stopped:
                if zero_since is None:
                    zero_since = now
                if now-zero_since >= .45:
                    reached = True
                    break
            else:
                zero_since = None
            if now-navigation_started > last_report+5:
                last_report += 5.
                print(name, "body", [round(x, 3), round(y, 3)], "error", round(distance, 3),
                      "far", status("far").split(" ")[0], "control", status("control"), flush=True)
        samples_with_obstacle = [p for p in trace if p["clearance"] is not None]
        min_clearance = min((p["clearance"] for p in samples_with_obstacle), default=None)
        violations = sum(p["clearance"] < .25-1e-4 for p in samples_with_obstacle)
        backward_displacement = (max(0., events[0]["body"][0] - min(p["x"] for p in trace
                                  if p["t"] >= events[0]["t"])) if events else 0.)
        report = {"case": name, "reached_by_measured_body_and_stopped": reached,
                  "wall_seconds": time.monotonic()-navigation_started,
                  "final_body": list(body()), "final_goal_error_m": trace[-1]["goal_distance"],
                  "body_displacement_m": math.hypot(*body()[:2]),
                  "maximum_absolute_y_m": max(abs(p["y"]) for p in trace),
                  "min_obstacle_center_clearance_m": min_clearance,
                  "planning_circle_radius_m": .25, "circle_violation_samples": violations,
                  "backward_displacement_after_add_m": backward_displacement,
                  "dynamic_added": dynamic_added, "original_sport_publishers": node.count_publishers("/api/sport/request"),
                  **counters, "hashes": hashes, "final_statuses": {key: status(key) for key in ("far", "planner", "control", "gate", "click")}}
        report["passed"] = (reached and report["body_displacement_m"] > 2.5 and violations == 0 and
                            counters["far_nonempty"] > 1 and counters["old_astar_nonempty"] == 0 and
                            counters["sport_moves"] > 5 and
                            (name not in ("dynamic_detour", "near_front_recovery") or dynamic_added) and
                            (name != "near_front_recovery" or
                             (counters["sport_reverse_requests"] > 0 and backward_displacement > .03)))
        print(json.dumps(report), flush=True)
        return report
    except Exception as error:
        report = {"case": name, "passed": False, "error": repr(error), "hashes": hashes,
                  "latest_statuses": {key: status(key) for key in ("far", "planner", "control", "gate", "click")}}
        print(json.dumps(report), flush=True)
        return report
    finally:
        (directory/"report.json").write_text(json.dumps(report, indent=2)+"\n")
        (directory/"trajectory.jsonl").write_text("".join(json.dumps(p)+"\n" for p in trace))
        (directory/"events.json").write_text(json.dumps(events, indent=2)+"\n")
        (directory/"far_routes.json").write_text(json.dumps(route_samples)+"\n")
        if process.poll() is None:
            # ros2 launch forwards SIGINT to its children. Sending to the whole
            # group first interrupts Python executors twice during teardown.
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=8.)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=4.)
        log.close()
        node.destroy_node()


if __name__ == "__main__":
    args.output.resolve().mkdir(parents=True, exist_ok=False)
    rclpy.init()
    results = []
    try:
        for case in args.cases.split(","):
            results.append(run_case(case))
        (args.output.resolve()/"report.json").write_text(json.dumps(results, indent=2)+"\n")
    finally:
        rclpy.shutdown()
    raise SystemExit(0 if all(result["passed"] for result in results) else 1)
