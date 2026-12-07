#!/usr/bin/env python3
"""Private fixture for the REAL FAR bridge and actual FAR route executable.

Requires ROS_DOMAIN_ID=197, ROS_LOCALHOST_ONLY=1 and FastDDS. No driver, SLAM,
kinematic simulator, command gate or Sport publisher is started. The fixture
publishes explicitly synthetic map-frame data directly to the real bridge.
The robot remains fixed while FAR must produce a clear route around a box.
"""

import argparse
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time


def require_isolation():
    required = {"ROS_DOMAIN_ID": "197", "ROS_LOCALHOST_ONLY": "1",
                "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}
    for key, expected in required.items():
        if os.environ.get(key) != expected:
            raise RuntimeError("Fixture requires %s=%s before importing ROS" % (key, expected))
    # A custom DDS profile could silently undo localhost-only discovery.
    for key in ("CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
        if os.environ.get(key):
            raise RuntimeError("Unset " + key + " for the private FAR fixture")


require_isolation()

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String


def load_module(name, filename):
    spec = importlib.util.spec_from_file_location(name, filename)
    if spec is None or spec.loader is None:
        raise RuntimeError("Cannot load " + str(filename))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


project = Path(__file__).resolve().parents[4]
bridge_module = load_module("tested_far_real_bridge", project / "scripts/pcd_far_real_bridge.py")
profile_module = load_module(
    "tested_far_shared_profile",
    Path(get_package_share_directory("vehicle_simulator")) / "launch/pcd_far_navigation_profile.py")


def box_points(box):
    x0, x1, y0, y1 = box
    result = []
    for axis in (0, 1):
        start, end = (x0, x1) if axis == 0 else (y0, y1)
        for value in np.linspace(start, end, int(math.ceil((end - start) / .04)) + 1):
            for boundary in ((y0, y1) if axis == 0 else (x0, x1)):
                x, y = (value, boundary) if axis == 0 else (boundary, value)
                for z in (.35, .40, .45, .50, .55, .60, .65):
                    result.append((x, y, z, z))
    return np.asarray(result, dtype=np.float32)


def clearance(x, y, boxes):
    return min(math.hypot(max(box[0] - x, 0., x - box[1]),
                          max(box[2] - y, 0., y - box[3])) for box in boxes)


def route_clearance(points, boxes):
    samples = []
    for start, end in zip(points[:-1], points[1:]):
        count = max(1, int(math.ceil(math.hypot(end[0] - start[0], end[1] - start[1]) / .02)))
        samples.extend((start[0] + (end[0] - start[0]) * part / count,
                        start[1] + (end[1] - start[1]) * part / count) for part in range(count + 1))
    return min(clearance(x, y, boxes) for x, y in samples)


def shared_parameters():
    directory = Path(get_package_share_directory("go2_ground_nav")) / "config"
    with (directory / "outdoor_ground_nav.yaml").open(encoding="utf-8") as source:
        planner = dict(yaml.safe_load(source)["go2_grid_planner"]["ros__parameters"])
    for filename in ("pcd_navigation_overrides.yaml", "pcd_competition_overrides.yaml"):
        with (directory / filename).open(encoding="utf-8") as source:
            planner.update(yaml.safe_load(source)["planner"])
    # Production launch replaces the outdoor YAML caps with its arguments.
    # Record those effective defaults even though this fixture runs only FAR.
    planner.update({"robot.sensor_offset_x": .22, "robot.sensor_offset_y": 0.,
                    "control.max_speed": .10, "control.max_yaw_rate": .20})
    profile_module.apply_far_planner_profile(planner, "competition", .10, 1.)
    assert planner["control.max_speed"] == .10 and planner["control.max_yaw_rate"] == .20
    assert math.isclose(planner["raw.forward_max_x"], .40, abs_tol=1e-9)
    filename = Path(get_package_share_directory("far_planner")) / "config/pcd_interactive_sim.yaml"
    with filename.open(encoding="utf-8") as source:
        far = dict(yaml.safe_load(source)["far_planner"]["ros__parameters"])
    profile_module.apply_far_native_profile(far, .22, .50, planner["grid.inflation_radius"])
    return planner, far


class Fixture(Node):
    def __init__(self):
        super().__init__("far_real_bridge_private_fixture")
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.static_box = (1.65, 2.25, -.40, .40)
        self.live_box = (2.80, 3.20, 1.20, 1.60)
        self.boxes = [self.static_box, self.live_box]
        floor = np.asarray([(i * .075, j * .075, 0., 0.)
                            for i in range(-20, 73) for j in range(-34, 35)], dtype=np.float32)
        self.static = np.concatenate((floor, box_points(self.static_box)))
        local_floor = floor[np.linalg.norm(floor[:, :2], axis=1) <= 4.]
        self.live = np.concatenate((local_floor, box_points(self.live_box)))
        self.candidates = floor
        self.ready_value = False
        self.publish_ready = self.publish_live = True
        self.snapshots, self.accepted_goals, self.paths = [], [], []
        self.click_statuses, self.far_statuses, self.scene_statuses = [], [], []
        self.static_pub = self.create_publisher(
            PointCloud2, "/far_pcd_terrain_adapter/terrain_cloud", retained)
        self.candidate_pub = self.create_publisher(
            PointCloud2, "/far_pcd_terrain_adapter/surface_candidates_debug", retained)
        self.live_pub = self.create_publisher(PointCloud2, "/terrain_map", qos_profile_sensor_data)
        self.scan_pub = self.create_publisher(PointCloud2, "/registered_scan", qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, "/state_estimation", qos_profile_sensor_data)
        self.ready_pub = self.create_publisher(Bool, "/localization_ready", 10)
        self.click_pub = self.create_publisher(PointStamped, "/go2_ground_nav/clicked_goal", 10)
        self.fixture_subscriptions = [
            self.create_subscription(PointCloud2, "/far_real/terrain_snapshot",
                                     lambda msg: self.snapshots.append(msg), 10),
            self.create_subscription(PointStamped, "/goal_point",
                                     lambda msg: self.accepted_goals.append(msg), 10),
            self.create_subscription(NavPath, "/far_planner/global_path",
                                     lambda msg: self.paths.append(msg), retained),
            self.create_subscription(String, "/go2_ground_nav/goal_click_status",
                                     lambda msg: self.click_statuses.append(msg.data), retained),
            self.create_subscription(String, "/far_planner/status",
                                     lambda msg: self.far_statuses.append(msg.data), retained),
            self.create_subscription(String, "/far_real/scene_status",
                                     lambda msg: self.scene_statuses.append(msg.data), retained),
        ]
        self.create_timer(.10, self.publish_inputs)

    def publish_inputs(self):
        stamp = self.get_clock().now().to_msg()
        self.static_pub.publish(bridge_module.cloud(self.static, stamp))
        self.candidate_pub.publish(bridge_module.cloud(self.candidates, stamp))
        if self.publish_live:
            message = bridge_module.cloud(self.live, stamp)
            self.live_pub.publish(message)
            self.scan_pub.publish(message)
        odom = Odometry()
        odom.header.frame_id, odom.header.stamp, odom.child_frame_id = "map", stamp, "body"
        # Map odometry refers to the sensor; the physical body starts at x=0.
        odom.pose.pose.position.x, odom.pose.pose.position.z = .22, .50
        odom.pose.pose.orientation.w = 1.
        self.odom_pub.publish(odom)
        if self.publish_ready:
            self.ready_pub.publish(Bool(data=self.ready_value))

    def click(self, x=4., y=0.):
        message = PointStamped()
        message.header.frame_id, message.header.stamp = "map", self.get_clock().now().to_msg()
        message.point.x, message.point.y = float(x), float(y)
        self.click_pub.publish(message)


def stop_process(process):
    if process is None or process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=5.)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=3.)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=3.)


def run(args):
    output = args.output.resolve() if args.output else Path(tempfile.mkdtemp(prefix="far_real_bridge_fixture_"))
    output.mkdir(parents=True, exist_ok=True)
    planner, far = shared_parameters()
    params_path = output / "far_parameters.yaml"
    params_path.write_text(yaml.safe_dump({"far_planner": {"ros__parameters": far}}), encoding="utf-8")
    executable = Path(get_package_prefix("far_planner")) / "lib/far_planner/far_planner"
    if not executable.is_file() or not os.access(str(executable), os.X_OK):
        raise RuntimeError("Missing FAR executable: " + str(executable))
    # The upstream binary defaults to far_planner_node; the production launch
    # explicitly names it far_planner. Match that name so node-scoped YAML is
    # applied (including headless operation and native competition clearance).
    command = [str(executable), "--ros-args", "-r", "__node:=far_planner",
               "--params-file", str(params_path)]
    for source, target in (("/odom_world", "/state_estimation"),
                           ("/terrain_cloud", "/far_real/terrain_snapshot"),
                           ("/terrain_local_cloud", "/terrain_map"),
                           ("/scan_cloud", "/registered_scan")):
        command.extend(("-r", source + ":=" + target))
    (output / "command.json").write_text(json.dumps(command, indent=2) + "\n", encoding="utf-8")
    report = {"passed": False, "domain": 197, "robot_integrated": False,
              "launched_executables": [str(executable)], "shared_competition_planner": planner}
    process = fixture = bridge = executor = None
    log = (output / "far.log").open("w", encoding="utf-8")
    rclpy.init(args=['--ros-args', '-p',
                    'input.reconnect_stale_after_sec:=' + str(args.reconnect_stale_after_sec)])
    started = time.monotonic()
    try:
        require_isolation()
        fixture = Fixture()
        bridge = bridge_module.FarRealBridge()
        executor = SingleThreadedExecutor()
        executor.add_node(fixture)
        executor.add_node(bridge)
        environment = dict(os.environ, ROS_LOG_DIR=str(output / "ros_logs"))
        process = subprocess.Popen(command, env=environment, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)

        def spin(seconds):
            until = time.monotonic() + seconds
            while time.monotonic() < until:
                require_isolation()
                if process.poll() is not None:
                    raise RuntimeError("FAR exited; inspect " + str(output / "far.log"))
                executor.spin_once(timeout_sec=.02)
                if fixture.count_publishers("/api/sport/request"):
                    raise AssertionError("Real Sport publisher appeared in private domain")

        def wait_for(predicate, timeout, message):
            until = time.monotonic() + timeout
            while not predicate():
                if time.monotonic() >= until:
                    raise AssertionError(message)
                spin(.05)

        def expect_rejected(prefix):
            before_status, before_goals = len(fixture.click_statuses), len(fixture.accepted_goals)
            fixture.click()
            wait_for(lambda: any(value.startswith(prefix) for value in fixture.click_statuses[before_status:]),
                     3., "Missing rejection " + prefix)
            spin(.20)
            assert len(fixture.accepted_goals) == before_goals, "Rejected click was forwarded to FAR"

        wait_for(lambda: fixture.click_pub.get_subscription_count() > 0, 5., "Bridge goal subscription missing")
        spin(.8)
        expect_rejected("REJECTED_NO_FRESH_MAP_LOCALIZATION")
        assert not fixture.snapshots, "Bridge published snapshots while localization was false"
        print("PASS: unlocalized goal rejected; no scene snapshot", flush=True)

        fixture.ready_value = True
        wait_for(lambda: bool(fixture.snapshots), 5., "Healthy bridge produced no terrain snapshot")
        fixture.publish_ready = False
        spin(1.0)
        expect_rejected("REJECTED_NO_FRESH_MAP_LOCALIZATION")
        fixture.publish_ready = True
        spin(.6)
        points = bridge_module.array_from_cloud(fixture.snapshots[-1], ("x", "y", "z", "intensity"))
        static_seen = ((points[:, 0] >= 1.64) & (points[:, 0] <= 2.26) &
                       (np.abs(points[:, 1]) <= .41) & (points[:, 3] > .3)).any()
        live_seen = ((points[:, 0] >= 2.79) & (points[:, 0] <= 3.21) &
                     (points[:, 1] >= 1.19) & (points[:, 1] <= 1.61) & (points[:, 3] > .3)).any()
        assert static_seen and live_seen, "Snapshot lost static or live classified obstacles"
        assert (points[:, 3] == 0.).sum() > 3000, "Complete supported PCD ground was lost"
        report["snapshot_points"] = len(points)
        report["snapshot_static_and_live_preserved"] = True
        print("PASS: expired-ready goal rejected; healthy snapshot retains static and live terrain", flush=True)

        goals_before, statuses_before = len(fixture.accepted_goals), len(fixture.click_statuses)
        fixture.click()
        wait_for(lambda: len(fixture.accepted_goals) > goals_before, 3., "Healthy goal was not forwarded")
        assert any(value.startswith("ACCEPTED_FAR_GOAL") for value in fixture.click_statuses[statuses_before:])
        accepted = fixture.accepted_goals[-1]
        assert accepted.header.frame_id == "map" and abs(accepted.point.z - .50) < 1e-6
        goal_tag = "goal_stamp_ns=" + str(accepted.header.stamp.sec * 1000000000 + accepted.header.stamp.nanosec)

        def valid_routes():
            return [path for path in fixture.paths if len(path.poses) >= 2 and
                    math.hypot(path.poses[-1].pose.position.x - 4., path.poses[-1].pose.position.y) <= .60]

        wait_for(lambda: bool(valid_routes()) and any(value.startswith("PATH_OK") and goal_tag in value.split()
                 for value in fixture.far_statuses), args.timeout,
                 "FAR produced no complete PATH_OK route around the box")
        route = valid_routes()[-1]
        route_points = [[pose.pose.position.x, pose.pose.position.y, pose.pose.position.z] for pose in route.poses]
        minimum = route_clearance(route_points, fixture.boxes)
        radius = float(planner["grid.inflation_radius"])
        assert minimum >= radius - .005, "FAR route intruded into competition circle clearance: %.4f" % minimum
        assert max(abs(point[1]) for point in route_points) > .55, "Expected a visible detour around central box"
        report.update(route_points=route_points, minimum_obstacle_clearance=minimum,
                      planning_radius=radius, healthy_goal_accepted=True, far_path_ok=True)
        print("PASS: native FAR route detours around box; minimum clearance %.3f m" % minimum, flush=True)

        fixture.publish_live = False
        spin(.9)
        snapshots_before = len(fixture.snapshots)
        spin(max(.7, args.reconnect_stale_after_sec + .7))
        assert len(fixture.snapshots) == snapshots_before, "Stale live terrain still produced fresh snapshots"
        expect_rejected("REJECTED_WAIT_PCD_AND_LIVE_TERRAIN")
        assert fixture.scene_statuses[-1].startswith("WAIT_FRESH_LOCALIZATION_PCD_AND_LIVE_TERRAIN")
        assert fixture.count_publishers("/api/sport/request") == 0
        report.update(stale_live_stops_snapshots=True, stale_live_goal_rejected=True,
                      original_sport_publishers=0, passed=True)
        print("PASS: stale live terrain stops snapshots and rejects goals; real Sport publishers=0", flush=True)
    except Exception as error:
        report["error"] = repr(error)
        raise
    finally:
        stop_process(process)
        if fixture is not None:
            report["final_original_sport_publishers"] = fixture.count_publishers("/api/sport/request")
            if report["final_original_sport_publishers"] != 0:
                report["passed"] = False
                report.setdefault("error", "Real Sport publisher present at final cleanup")
            report["click_statuses"] = fixture.click_statuses
            report["far_statuses"] = fixture.far_statuses[-12:]
            report["scene_statuses"] = fixture.scene_statuses[-8:]
        report["wall_seconds"] = time.monotonic() - started
        (output / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        if executor is not None:
            executor.shutdown()
        for node in (bridge, fixture):
            if node is not None:
                node.destroy_node()
        rclpy.shutdown()
        log.close()
        print("Fixture artifacts:", output, flush=True)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--timeout", type=float, default=45., help="Maximum wait for a complete FAR route")
    parser.add_argument("--reconnect-stale-after-sec", type=float, default=0.,
                        help="Exercise input recovery while missing terrain must remain rejected")
    arguments = parser.parse_args()
    result = run(arguments)
    raise SystemExit(0 if result["passed"] else 1)
