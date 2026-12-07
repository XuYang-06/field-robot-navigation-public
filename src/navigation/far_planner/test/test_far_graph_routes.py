#!/usr/bin/env python3
"""Isolated FAR route contract/regression with complete synthetic terrain.

Source Foxy, the workspace and the tested install first. This launches FAR only
on localhost FastDDS domain 190. Robot locations are explicit odometry snapshots,
not a closed-loop locomotion simulation, and no Sport publisher is created.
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
import traceback

import yaml

os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "190"
for _name in ("CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
    os.environ.pop(_name, None)

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Empty, Header, String


def cloud(points):
    array = np.asarray(points, dtype=np.float32).reshape((-1, 4))
    return PointCloud2(header=Header(frame_id="map"), height=1, width=len(array),
                       fields=[PointField(name=name, offset=i*4, datatype=7, count=1)
                               for i, name in enumerate(("x", "y", "z", "intensity"))],
                       is_bigendian=False, point_step=16, row_step=16*len(array),
                       is_dense=True, data=array.tobytes())


def scene_cloud(rectangles):
    ground = np.array([(x, y, 0., 0.) for x in np.arange(-3.1, 5.11, .1)
                       for y in np.arange(-3.1, 3.11, .1)], dtype=np.float32)
    all_points = [ground]
    for xmin, xmax, ymin, ymax in rectangles:
        # Dense faces and multiple heights supply real contour support after
        # FAR's 10 cm voxel filter. Ground remains separately classified.
        xs = np.linspace(xmin, xmax, max(2, int(math.ceil((xmax-xmin)/.05))+1))
        ys = np.linspace(ymin, ymax, max(2, int(math.ceil((ymax-ymin)/.05))+1))
        perimeter = [(x, y) for x in xs for y in (ymin, ymax)]
        perimeter += [(x, y) for x in (xmin, xmax) for y in ys]
        all_points.append(np.array([(x, y, z, z) for x, y in perimeter
                                    for z in (.30, .40, .50, .60, .70, .80)], dtype=np.float32))
    return cloud(np.concatenate(all_points))


def route_geometry(points, rectangles):
    if len(points) < 2:
        return {"valid": False, "reason": "empty_or_partial_path"}
    array = np.array(points, dtype=float)
    if not np.all(np.isfinite(array)):
        return {"valid": False, "reason": "nonfinite_path"}
    segments = np.linalg.norm(np.diff(array, axis=0), axis=1)
    sampled = []
    for a, b in zip(array[:-1], array[1:]):
        count = max(1, int(math.ceil(np.linalg.norm(b[:2]-a[:2])/.01)))
        sampled.extend(a + (b-a)*t for t in np.linspace(0., 1., count+1))
    samples = np.array(sampled)
    distances = []
    for xmin, xmax, ymin, ymax in rectangles:
        dx = np.maximum(np.maximum(xmin-samples[:, 0], samples[:, 0]-xmax), 0.)
        dy = np.maximum(np.maximum(ymin-samples[:, 1], samples[:, 1]-ymax), 0.)
        distances.append(float(np.min(np.hypot(dx, dy))))
    return {"valid": True, "minimum_clearance_m": min(distances),
            "maximum_segment_m": float(np.max(segments)),
            "path_length_m": float(np.sum(segments)), "points": len(points)}


class Fixture:
    def __init__(self, install, output, production_extent=False, extra_parameters=None):
        self.output = output
        self.node = rclpy.create_node("far_graph_route_fixture")
        self.started = time.monotonic()
        self.phase = "startup"
        self.paths, self.statuses = [], []
        self.trace = (output / "messages.jsonl").open("w", encoding="utf-8")
        self.log = (output / "far.log").open("w", encoding="utf-8")
        self.process = None
        self.body = (-1.5, 0.)
        self.map_message = scene_cloud([])
        self.last_publish = 0.
        self.max_original_sport_publishers = 0
        path_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscriptions = [
            self.node.create_subscription(RosPath, "/far_planner/global_path", self.on_path, path_qos),
            self.node.create_subscription(String, "/far_planner/status", self.on_status, path_qos),
        ]
        # Read-only preflight before adding any fixture publishers.
        deadline = time.monotonic()+1.
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.05)
        for topic in ("/api/sport/request", "/odom_world", "/terrain_cloud", "/far_planner/global_path"):
            if self.node.count_publishers(topic):
                raise RuntimeError("Domain 190 occupied: " + topic)
        self.odom_pub = self.node.create_publisher(Odometry, "/odom_world", qos_profile_sensor_data)
        self.map_pub = self.node.create_publisher(PointCloud2, "/terrain_cloud", qos_profile_sensor_data)
        self.local_pub = self.node.create_publisher(PointCloud2, "/terrain_local_cloud", qos_profile_sensor_data)
        self.goal_pub = self.node.create_publisher(PointStamped, "/goal_point", 10)
        self.reset_pub = self.node.create_publisher(Empty, "/reset_visibility_graph", 10)
        executable = install / "far_planner/lib/far_planner/far_planner"
        config = install / "far_planner/share/far_planner/config/pcd_interactive_sim.yaml"
        if not config.is_file():
            raise RuntimeError("Production FAR simulation config missing: " + str(config))
        production_parameters = yaml.safe_load(config.read_text())["far_planner"]["ros__parameters"]
        # Geometry, classification, smoothing, graph votes and goal adjustment
        # come unchanged from the actual production simulation profile. Only
        # the map extent and verbose diagnostics differ in this small fixture.
        overrides = {
            "sensor_range": "12.0", "terrain_range": "12.0",
            "map_handler/map_grid_max_length": "30.0", "map_handler/map_grad_max_height": "6.0",
            "is_debug_output": "true",
        }
        if production_extent:
            overrides = {"is_debug_output": "true"}
        if extra_parameters:
            overrides.update({key: json.dumps(value) for key, value in extra_parameters.items()})
        # Foxy's CLI lexer rejects FAR's historical slash-containing parameter
        # names. Preserve those names through a separate YAML override file.
        override_config = output / "fixture_overrides.yaml"
        override_config.write_text(yaml.safe_dump({"far_planner": {"ros__parameters": {
            key: yaml.safe_load(value) for key, value in overrides.items()}}}), encoding="utf-8")
        command = [str(executable), "--ros-args", "-r", "__node:=far_planner", "--params-file", str(config),
                   "--params-file", str(override_config)]
        self.process = subprocess.Popen(command, stdout=self.log, stderr=subprocess.STDOUT)
        self.metadata = {"executable": str(executable.resolve()),
                         "executable_sha256": hashlib.sha256(executable.read_bytes()).hexdigest(),
                         "command": command, "domain": 190, "scope": "FAR routes with odometry snapshots; no controller/Sport",
                         "config": str(config), "config_sha256": hashlib.sha256(config.read_bytes()).hexdigest(),
                         "production_parameters": production_parameters, "overrides": overrides}

    def record(self, kind, **data):
        event = {"t": time.monotonic()-self.started, "phase": self.phase, "kind": kind, **data}
        self.trace.write(json.dumps(event)+"\n")
        self.trace.flush()

    def on_path(self, message):
        points = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in message.poses]
        record = {"time": time.monotonic(), "frame": message.header.frame_id, "points": points}
        self.paths.append(record)
        self.record("path", frame=record["frame"], points=points)

    def on_status(self, message):
        self.statuses.append((time.monotonic(), message.data))
        self.record("status", status=message.data)

    def spin(self, duration):
        deadline = time.monotonic()+duration
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                raise RuntimeError("FAR exited: " + str(self.process.returncode))
            now = time.monotonic()
            count = self.node.count_publishers("/api/sport/request")
            self.max_original_sport_publishers = max(self.max_original_sport_publishers, count)
            if count:
                raise RuntimeError("Unexpected Sport publisher in isolated domain")
            if now-self.last_publish >= .1:
                stamp = self.node.get_clock().now().to_msg()
                odom = Odometry(header=Header(frame_id="map", stamp=stamp), child_frame_id="body")
                yaw = self.body[2] if len(self.body) > 2 else 0.
                odom.pose.pose.position.x = self.body[0]+.22*math.cos(yaw)
                odom.pose.pose.position.y = self.body[1]+.22*math.sin(yaw)
                odom.pose.pose.position.z = getattr(self, "sensor_z", .5)
                odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
                self.odom_pub.publish(odom)
                self.map_message.header.stamp = stamp
                self.map_pub.publish(self.map_message)
                self.local_pub.publish(self.map_message)
                self.last_publish = now
            rclpy.spin_once(self.node, timeout_sec=.02)

    def set_scene(self, name, rectangles, body=None):
        self.phase = name
        if body is not None:
            self.body = body
        self.map_message = scene_cloud(rectangles)
        self.record("scene", body=self.body, rectangles=rectangles)

    def goal(self, xy):
        message = PointStamped(header=Header(frame_id="map", stamp=self.node.get_clock().now().to_msg()))
        message.point.x, message.point.y, message.point.z = float(xy[0]), float(xy[1]), .5
        self.goal_pub.publish(message)
        self.record("goal", xy=xy)

    def stable_route(self, rectangles, goal, predicate=lambda points: True, timeout=18.):
        started = time.monotonic()
        stable_since = None
        inspected = len(self.paths)
        accepted = []
        failures = []
        while time.monotonic()-started < timeout:
            self.spin(.1)
            for route in self.paths[inspected:]:
                points = route["points"]
                geometry = route_geometry(points, rectangles)
                valid = bool(geometry["valid"] and route["frame"] == "map")
                if valid:
                    valid = (geometry["maximum_segment_m"] <= .15001 and
                             geometry["minimum_clearance_m"] > .001 and
                             math.dist(points[0][:2], self.body) <= .03 and
                             math.dist(points[-1][:2], goal) <= .31 and predicate(points))
                if valid:
                    if stable_since is None:
                        stable_since = route["time"]
                    accepted.append((route, geometry))
                else:
                    stable_since = None
                    accepted.clear()
                    failures.append(geometry)
            inspected = len(self.paths)
            if stable_since is not None and time.monotonic()-stable_since >= 2. and len(accepted) >= 7:
                route, geometry = accepted[-1]
                # Continue testing route topology even if FAR's nominal
                # clearance differs from the real graph polyline clearance.
                # Report that deficit as a failed check, never silently relax
                # it to turn this case green.
                minimum_clearance = min(g["minimum_clearance_m"] for _, g in accepted)
                clearance_passed = minimum_clearance >= .24
                result = {"passed": clearance_passed, "topology_passed": True,
                          "clearance_passed": clearance_passed,
                          "required_clearance_m": .25, "discretization_tolerance_m": .01,
                          "stable_minimum_clearance_m": minimum_clearance,
                          "stable_heartbeats": len(accepted),
                          "elapsed_sec": time.monotonic()-started, **geometry,
                          "body": self.body, "goal": goal, "route": route["points"],
                          "transient_rejections": len(failures)}
                print(self.phase + (": PASS " if clearance_passed else ": FAIL_CLEARANCE ") +
                      json.dumps({k: v for k, v in result.items() if k != "route"}), flush=True)
                return result
        raise AssertionError(self.phase+": no continuously valid FAR route; statuses="+
                             repr([s for _, s in self.statuses[-6:]])+" geometry="+repr(failures[-4:]))

    def close(self):
        if self.process is not None and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                self.process.wait(timeout=5.)
        self.trace.close()
        self.log.close()
        self.node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--install", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--inflate-cells", type=int, choices=(0, 1, 2),
                        help="Explicit recorded contour-inflation comparison override")
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    os.environ["ROS_LOG_DIR"] = str(output / "ros_logs")
    rclpy.init()
    fixture = None
    result = {"passed": False, "phases": {}, "limitations": "Static odometry snapshots and exact synthetic geometry, not locomotion or sensor realism."}
    try:
        extra = {} if args.inflate_cells is None else {"c_detector/inflate_cells": args.inflate_cells}
        fixture = Fixture(args.install.resolve(), output, extra_parameters=extra)
        result.update(fixture.metadata)
        # The boundary makes the blocked-side case a true topological change.
        walls = [(-3.1, -3., -3.1, 3.1), (5., 5.1, -3.1, 3.1),
                 (-3.1, 5.1, -3.1, -3.), (-3.1, 5.1, 3., 3.1)]
        box = (0., 1., -.6, .6)
        original = walls + [box]
        start, goal = (-1.5, 0.), (3.5, 0.)
        corridor = walls + [(-2.5, 4.5, .3, .45), (-2.5, 4.5, -.45, -.3)]
        fixture.set_scene("corridor_60cm", corridor, start)
        fixture.spin(4.)
        fixture.goal(goal)
        result["phases"][fixture.phase] = fixture.stable_route(corridor, goal,
            predicate=lambda path: max(abs(p[1]) for p in path) < .3)
        fixture.reset_pub.publish(Empty())
        fixture.spin(.5)
        fixture.set_scene("box_detour", original, start)
        fixture.spin(4.)
        fixture.goal(goal)
        detour = fixture.stable_route(original, goal,
            predicate=lambda path: any(abs(p[1]) > .65 for p in path))
        result["phases"][fixture.phase] = detour
        mid = min(detour["route"], key=lambda p: abs(p[0]-.5))
        side = 1 if mid[1] >= 0. else -1
        committed = (.5, side*1.25)
        fixture.set_scene("advance_odometry_snapshot", original, committed)
        fixture.spin(3.)
        wall = (1., 1.3, -.6, 3.1) if side > 0 else (1., 1.3, -3.1, .6)
        blocked = original + [wall]
        fixture.set_scene("blocked_branch_reverse_route", blocked)
        reverse = fixture.stable_route(blocked, goal,
            predicate=lambda path: path[min(3, len(path)-1)][0] < committed[0]-.04 and
            any(p[1]*side < -.8 for p in path), timeout=24.)
        result["phases"][fixture.phase] = reverse
        fixture.set_scene("removed_obstacle_recovery", original)
        cleared = fixture.stable_route(original, goal,
            predicate=lambda path: path[min(3, len(path)-1)][0] > committed[0]+.04,
            timeout=24.)
        result["phases"][fixture.phase] = cleared
        fixture.set_scene("new_goal_return", original, goal)
        fixture.spin(1.)
        fixture.goal(start)
        returned = fixture.stable_route(original, start,
            predicate=lambda path: path[min(3, len(path)-1)][0] < goal[0]-.04)
        result["phases"][fixture.phase] = returned
        # Regression for the actual closed-loop failures: moving the raster
        # origin a few centimetres previously collapsed 27 cm clearance to
        # 24.8 cm (static box) or 22.2 cm (inserted box), indefinitely.
        for name, rectangle, body in (
            ("shifted_origin_static_box", (1.1, 1.7, -.4, .4), (.048, -.008)),
            ("shifted_origin_inserted_box", (1.3, 1.7, -.2, .2), (.665, .052)),
        ):
            fixture.reset_pub.publish(Empty())
            fixture.spin(.5)
            regression_scene = walls + [rectangle]
            fixture.set_scene(name, regression_scene, body)
            fixture.spin(4.)
            fixture.goal((3., 0.))
            result["phases"][fixture.phase] = fixture.stable_route(regression_scene, (3., 0.))
        fixture.phase = "reset_clears_route"
        fixture.reset_pub.publish(Empty())
        reset_time = time.monotonic()
        fixture.spin(3.)
        reset_paths = [p for p in fixture.paths if p["time"] > reset_time+.4]
        assert len(reset_paths) >= 7 and all(not p["points"] for p in reset_paths), "Reset left stale nonempty route"
        result["phases"][fixture.phase] = {"passed": True, "empty_heartbeats": len(reset_paths)}
        result["passed"] = all(phase["passed"] for phase in result["phases"].values())
    except Exception as error:
        result["error"] = str(error)
        result["traceback"] = traceback.format_exc()
        print(result["traceback"], flush=True)
    finally:
        if fixture is not None:
            result["max_original_sport_publishers"] = fixture.max_original_sport_publishers
            fixture.close()
        rclpy.shutdown()
        (output / "report.json").write_text(json.dumps(result, indent=2)+"\n", encoding="utf-8")
    print("RESULT " + str(output / "report.json"), flush=True)
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
