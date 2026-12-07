#!/usr/bin/env python3
"""Real-PCD FAR route and reverse-arrival test against an existing domain-188 sim.

No stack is launched and no velocity command is published by this test. It uses
RViz's initial-pose/point interfaces and observes the real gate's FAKE Sport
requests plus integrated odometry. An optional fresh --output directory records
events, trajectory/commands, and a JSON summary, including failures.
"""
import argparse
import collections
import csv
import json
import math
import os
from pathlib import Path
import re
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from unitree_api.msg import Request


def require_private_domain():
    expected = {"ROS_DOMAIN_ID": "188", "ROS_LOCALHOST_ONLY": "1",
                "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}
    if any(os.environ.get(key) != value for key, value in expected.items()):
        raise RuntimeError("Test requires ONLY private FastDDS localhost domain 188: " + repr(expected))
    if os.environ.get("CYCLONEDDS_URI"):
        raise RuntimeError("Unset inherited CYCLONEDDS_URI before this isolated test")


def cell_xy(grid, index):
    return (grid.info.origin.position.x + (index % grid.info.width + .5)*grid.info.resolution,
            grid.info.origin.position.y + (index // grid.info.width + .5)*grid.info.resolution)


def cell_index(grid, xy):
    x = math.floor((xy[0]-grid.info.origin.position.x)/grid.info.resolution)
    y = math.floor((xy[1]-grid.info.origin.position.y)/grid.info.resolution)
    if not (0 <= x < grid.info.width and 0 <= y < grid.info.height):
        return None
    return y*grid.info.width+x


def choose_goal(grid, start):
    """Use the actual inflated local grid to choose a supported ~1 m segment."""
    initial = cell_index(grid, start)
    if initial is None or grid.data[initial] != 0:
        raise RuntimeError("Initial body cell is not free in current actual grid")
    width, height = grid.info.width, grid.info.height
    queue, visited, candidates = collections.deque([initial]), {initial}, []
    while queue:
        index = queue.popleft()
        x, y = index % width, index // width
        wx, wy = cell_xy(grid, index)
        distance = math.hypot(wx-start[0], wy-start[1])
        if .95 <= distance <= 1.25:
            # Prefer a nearly straight +X segment so the unchanged outbound
            # heading makes the return goal an actual reverse-tracking case.
            samples = max(2, math.ceil(distance/(grid.info.resolution*.4)))
            line = [cell_index(grid, (start[0]+(wx-start[0])*i/samples,
                                      start[1]+(wy-start[1])*i/samples))
                    for i in range(samples+1)]
            if all(i is not None and grid.data[i] == 0 for i in line):
                score = abs(wy-start[1]) + .1*abs(distance-1.1) + (0 if wx > start[0] else 3)
                candidates.append((score, wx, wy))
        if distance > 1.5:
            continue
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            xx, yy = x+dx, y+dy
            neighbour = yy*width+xx
            if (0 <= xx < width and 0 <= yy < height and neighbour not in visited and
                    grid.data[neighbour] == 0):
                queue.append(neighbour)
                visited.add(neighbour)
    if not candidates:
        raise RuntimeError("No connected, straight supported ~1 m goal in actual PCD grid")
    _, x, y = min(candidates)
    return x, y


class FarFixture:
    def __init__(self, output):
        self.node = rclpy.create_node("far_interactive_private_188_test")
        self.started = time.monotonic()
        self.messages, self.message_times, self.subs = {}, {}, []
        self.samples, self.sport, self.events, self.routes = [], [], [], []
        self.reached_events = []
        self.adapter_nonempty_paths = 0
        self.offset = .22
        self.phase = "setup"
        self.output = output
        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, topic, typ, qos in (
                ("grid", "/go2_ground_nav/grid", OccupancyGrid, 10),
                ("ready", "/localization_ready", Bool, 10),
                ("full", "/far_pcd_terrain_adapter/full_map", PointCloud2, retained),
                ("far", "/far_planner/status", String, retained),
                ("click", "/go2_ground_nav/goal_click_status", String, retained),
                ("scene", "/far_sim/scene_status", String, retained),
                ("control", "/go2_ground_nav/control_status", String, 10),
                ("planner", "/go2_ground_nav/status", String, 10),
                ("gate", "/go2_ground_nav/gate_status", String, 10)):
            self.subs.append(self.node.create_subscription(typ, topic,
                lambda message, key=key: self.receive(key, message), qos))
        self.subs.extend([
            self.node.create_subscription(Odometry, "/state_estimation", self.on_odom, qos_profile_sensor_data),
            self.node.create_subscription(NavPath, "/far_planner/global_path", self.on_route, retained),
            self.node.create_subscription(NavPath, "/far_pcd_terrain_adapter/global_guide_path",
                                          self.on_adapter_route, retained),
            self.node.create_subscription(Request, "/simulation_only/sport_request", self.on_sport, 10),
        ])
        self.pose_pub = self.node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.goal_pub = self.node.create_publisher(PointStamped, "/go2_ground_nav/clicked_goal", 10)

    def event(self, kind, **fields):
        record = {"wall_s": time.monotonic()-self.started, "phase": self.phase,
                  "event": kind, **fields}
        self.events.append(record)
        print(json.dumps(record, ensure_ascii=False), flush=True)

    def receive(self, key, message):
        value = message.data if isinstance(message, String) else message
        if key == "far" and value.startswith("GOAL_REACHED"):
            self.reached_events.append((time.monotonic(), value))
        if isinstance(value, str) and value != self.messages.get(key):
            self.events.append({"wall_s": time.monotonic()-self.started, "phase": self.phase,
                                "event": "status", "source": key, "value": value})
        self.messages[key] = value
        self.message_times[key] = time.monotonic()

    def on_odom(self, message):
        pose = message.pose.pose
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        x, y = pose.position.x-self.offset*math.cos(yaw), pose.position.y-self.offset*math.sin(yaw)
        self.messages["body"] = (x, y, yaw)
        self.samples.append((time.monotonic(), self.phase, x, y, yaw))

    def on_route(self, message):
        self.messages["route"] = message
        if message.poses:
            p = message.poses[-1].pose.position
            self.routes.append((time.monotonic(), self.phase, len(message.poses), p.x, p.y))

    def on_adapter_route(self, message):
        if message.poses:
            self.adapter_nonempty_paths += 1

    def on_sport(self, message):
        vx = vy = wz = 0.
        if message.header.identity.api_id == 1008:
            values = json.loads(message.parameter)
            vx, vy, wz = float(values["x"]), float(values["y"]), float(values["z"])
        self.sport.append((time.monotonic(), self.phase, message.header.identity.api_id, vx, vy, wz))

    def graph_checks(self):
        if self.node.count_publishers("/api/sport/request") != 0:
            raise RuntimeError("Real Sport publisher appeared in test domain")
        if self.adapter_nonempty_paths:
            raise RuntimeError("Adapter published a nonempty A* path: FAR must be sole route authority")

    def spin(self, seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.03)
            self.graph_checks()

    def wait_for(self, predicate, timeout, description):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            self.spin(.05)
            if predicate():
                return
        raise RuntimeError("Timeout: " + description + "; statuses=" + repr(self.statuses()))

    def statuses(self):
        return {key: value for key, value in self.messages.items() if isinstance(value, str)}

    def read_parameters(self):
        client = self.node.create_client(GetParameters, "/pcd_navigation_interactive_sim/get_parameters")
        self.wait_for(client.service_is_ready, 5., "simulation parameter service")
        request = GetParameters.Request()
        request.names = ["sensor_offset_x", "simulation_speed"]
        future = client.call_async(request)
        self.wait_for(future.done, 5., "simulation parameters response")
        values = future.result().values
        self.offset = values[0].double_value
        speed = values[1].double_value
        if abs(speed-3.) > 1e-6:
            raise RuntimeError("This test requires actual simulation_speed=3, got " + str(speed))
        return {"sensor_offset_x": self.offset, "simulation_speed": speed}

    def set_pose(self, xy, yaw):
        message = PoseWithCovarianceStamped()
        message.header.frame_id = "map"
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.pose.pose.position.x, message.pose.pose.position.y = xy
        message.pose.pose.orientation.z, message.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        self.pose_pub.publish(message)
        self.event("initial_pose", xy=xy, yaw=yaw)
        self.spin(1.6)
        self.wait_for(lambda: "ready" in self.messages and self.messages["ready"].data and
                      "body" in self.messages and math.dist(self.messages["body"][:2], xy) < .03,
                      15., "initialized pose and supported terrain")

    def goal_matches(self, text, goal):
        match = re.search(r"original_goal=([-+0-9.eE]+),([-+0-9.eE]+),", text)
        return match is not None and math.hypot(float(match[1])-goal[0], float(match[2])-goal[1]) < .01

    def run_leg(self, phase, goal, timeout, require_reverse=False):
        self.phase = phase
        origin = self.messages["body"][:2]
        started = time.monotonic()
        message = PointStamped()
        message.header.frame_id = "map"
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.point.x, message.point.y = goal
        self.goal_pub.publish(message)
        self.event("goal", xy=goal)
        report = {"name": phase, "start_body_xy": origin, "goal_xy": goal, "reached": False}
        last_progress = started
        while time.monotonic()-started < timeout:
            self.spin(.1)
            click = self.messages.get("click", "")
            if self.message_times.get("click", 0) >= started and click.startswith("REJECTED"):
                raise RuntimeError(click)
            status = self.messages.get("far", "")
            if any(stamp >= started and self.goal_matches(text, goal)
                   for stamp, text in self.reached_events):
                report["reached"] = True
                break
            if time.monotonic()-last_progress > 5.:
                last_progress = time.monotonic()
                self.event("progress", body=self.messages.get("body"), far=status,
                           control=self.messages.get("control"))
        # Arrival must revoke motion in the actual gate and remain stable.
        arrival_body = self.messages["body"][:2]
        self.spin(1.)
        end = time.monotonic()
        samples = [sample for sample in self.samples if sample[1] == phase]
        commands = [sample for sample in self.sport if sample[1] == phase]
        routes = [route for route in self.routes if route[1] == phase and math.dist(route[3:5], goal) < .65]
        travelled = sum(math.dist(a[2:4], b[2:4]) for a, b in zip(samples, samples[1:]))
        reverse_distance = sum(max(0., -((b[2]-a[2])*math.cos(a[4])+(b[3]-a[3])*math.sin(a[4])))
                               for a, b in zip(samples, samples[1:]))
        recent = [cmd for cmd in commands if cmd[0] > end-.45]
        stopped = bool(recent) and all(abs(cmd[3])+abs(cmd[4])+abs(cmd[5]) < 1e-5 for cmd in recent)
        report.update({"wall_seconds": end-started, "final_body_xy": self.messages["body"][:2],
            "distance_to_clicked_goal_m": math.dist(self.messages["body"][:2], goal),
            "integrated_travel_m": travelled, "net_displacement_m": math.dist(origin, self.messages["body"][:2]),
            "integrated_reverse_distance_m": reverse_distance,
            "positive_gate_commands": sum(cmd[3] > .001 for cmd in commands),
            "negative_gate_commands": sum(cmd[3] < -.001 for cmd in commands),
            "max_far_path_poses": max((route[2] for route in routes), default=0),
            "stopped_after_arrival": stopped,
            "post_arrival_drift_m": math.dist(arrival_body, self.messages["body"][:2]),
            "last_statuses": self.statuses()})
        report["passed"] = (report["reached"] and report["max_far_path_poses"] > 1 and
                            report["net_displacement_m"] > .30 and stopped and
                            report["distance_to_clicked_goal_m"] < .65 and
                            (not require_reverse or (report["negative_gate_commands"] > 0 and reverse_distance > .10)))
        self.event("leg_result", **report)
        return report

    def pause(self):
        client = self.node.create_client(SetBool, "/simulation/pause")
        if client.wait_for_service(timeout_sec=.3):
            request = SetBool.Request()
            request.data = True
            future = client.call_async(request)
            deadline = time.monotonic()+1.
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=.04)

    def save(self, report):
        if self.output is None:
            return
        (self.output / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n")
        with (self.output / "events.jsonl").open("w") as stream:
            for event in self.events:
                stream.write(json.dumps(event, ensure_ascii=False)+"\n")
        for name, header, rows in (
                ("trajectory.csv", ("wall_s", "phase", "body_x", "body_y", "body_yaw"), self.samples),
                ("gated_commands.csv", ("wall_s", "phase", "api_id", "vx", "vy", "wz"), self.sport)):
            with (self.output / name).open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(header)
                for row in rows:
                    writer.writerow((row[0]-self.started, *row[1:]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="Fresh result directory; never overwrites existing data")
    parser.add_argument("--timeout", type=float, default=90., help="Wall-clock limit per leg")
    args = parser.parse_args()
    require_private_domain()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive")
    if args.output:
        args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    fixture = FarFixture(args.output)
    report = {"scope": "actual PCD + FAR graph routes + actual local planner and fake Sport gate",
              "domain": 188, "passed": False, "legs": []}
    try:
        fixture.wait_for(lambda: all(key in fixture.messages for key in ("full", "grid", "body", "far")),
                         30., "actual PCD, local grid, odometry and FAR")
        if fixture.node.count_publishers("/far_planner/global_path") != 1:
            raise RuntimeError("Expected exactly one FAR global-path publisher")
        # DDS can deliver the first grid/path samples before endpoint graph
        # discovery is complete. Keep the same requirement, but await discovery.
        fixture.wait_for(lambda: any(endpoint.node_name == "go2_grid_planner" for endpoint in
                         fixture.node.get_subscriptions_info_by_topic("/far_planner/global_path")),
                         5., "local grid planner subscription to FAR's path")
        if any(endpoint.node_name == "go2_grid_planner" for endpoint in
               fixture.node.get_subscriptions_info_by_topic("/far_pcd_terrain_adapter/global_guide_path")):
            raise RuntimeError("Local grid planner still subscribes to the adapter's A* path")
        report["parameters"] = fixture.read_parameters()
        grid = fixture.messages["grid"]
        free = [index for index, value in enumerate(grid.data) if value == 0]
        if not free:
            raise RuntimeError("Actual grid contains no free cells")
        initial = min(free, key=lambda index: math.hypot(*cell_xy(grid, index)))
        start = cell_xy(grid, initial)
        target = choose_goal(grid, start)
        heading = math.atan2(target[1]-start[1], target[0]-start[0])
        fixture.set_pose(start, heading)
        # A reset rebuilds FAR; wait for the graph before submitting the goal.
        fixture.wait_for(lambda: fixture.messages.get("far", "").startswith("IDLE"), 30., "rebuilt FAR graph")
        report["full_map_display_points"] = fixture.messages["full"].width
        report["legs"].append(fixture.run_leg("outbound", target, args.timeout))
        if not report["legs"][-1]["passed"]:
            raise RuntimeError("Outbound FAR arrival test failed")
        # No teleport, orientation reset or fake velocity: same body heads back
        # to the original start via the FAR goal API and actual reverse control.
        report["legs"].append(fixture.run_leg("return_reverse", start, args.timeout, require_reverse=True))
        if not report["legs"][-1]["passed"]:
            raise RuntimeError("Return FAR arrival/reverse-motion test failed")
        report["passed"] = True
    except Exception as error:
        report["error"] = str(error)
    finally:
        report["original_sport_publishers"] = fixture.node.count_publishers("/api/sport/request")
        report["adapter_astar_path_publishers"] = fixture.node.count_publishers("/far_pcd_terrain_adapter/global_guide_path")
        report["adapter_nonempty_astar_paths"] = fixture.adapter_nonempty_paths
        report["far_global_path_publishers"] = fixture.node.count_publishers("/far_planner/global_path")
        report["last_statuses"] = fixture.statuses()
        fixture.pause()
        fixture.save(report)
        print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
        fixture.node.destroy_node()
        rclpy.shutdown()
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
