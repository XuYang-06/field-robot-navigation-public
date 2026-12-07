#!/usr/bin/env python3
"""Exercise separately launched Hybrid planner/follower nodes on an isolated ROS domain.

Publishes synthetic terrain, shared obstacles and ideal odometry; integrates
cmd_vel_raw in an ideal unicycle model. Does not launch a USB bridge or publish
checked/final actuator commands. ROS imports are deferred, so --help works on a
machine without ROS. Launch planner/follower in the SAME --domain-id first.
"""

import argparse
import collections
import json
import math
import os
from pathlib import Path
import re
import struct
import time

from replay_metrics import command_metrics, path_metrics, stats, wrap, write_json


CASES = {
    "straight": {"start": [0., 0., 0.], "goal": [4., 0.]},
    "left": {"start": [0., 0., 0.], "goal": [3., 2.]},
    "right": {"start": [0., 0., 0.], "goal": [3., -2.]},
    "obstacle": {"start": [0., 0., 0.], "goal": [4., 0.], "obstacle": True},
    "dynamic": {"start": [0., 0., 0.], "goal": [4.5, 0.], "dynamic": True},
    "behind": {"start": [0., 0., 0.], "goal": [-2., 0.]},
}


def rectangle_points(xmin, xmax, ymin, ymax, step=.1):
    return [(xmin + i * step, ymin + j * step, .3, 1.)
            for i in range(round((xmax - xmin) / step) + 1)
            for j in range(round((ymax - ymin) / step) + 1)]


def arrival_reason(distance, tracking_state, stopped_seconds, tolerance=.25,
                   planner_goal_reached=False, phase=None, require_terminal=False):
    """Planner completion may clear the path before follower GOAL_REACHED arrives."""
    if distance > tolerance:
        return None
    if tracking_state == "GOAL_REACHED":
        return "FOLLOWER_GOAL_REACHED_WITHIN_TOLERANCE"
    if phase in ("SPIN", "CUSP_ALIGN", "CUSP_STOP", "SWITCH_BRAKE"):
        return None
    if planner_goal_reached and stopped_seconds >= .25:
        return "PLANNER_GOAL_REACHED_AND_STOPPED"
    if require_terminal:
        return None
    if stopped_seconds >= .25:
        return "GEOMETRIC_TOLERANCE_AND_STOPPED"
    return None


def advance_exact(pose, speed, omega, dt):
    x, y, heading = pose
    angle = heading + omega * dt
    if abs(omega) < 1e-10:
        return [x + speed * math.cos(heading) * dt,
                y + speed * math.sin(heading) * dt, wrap(angle)]
    return [x + speed / omega * (math.sin(angle) - math.sin(heading)),
            y - speed / omega * (math.cos(angle) - math.cos(heading)), wrap(angle)]


def diffdrive_path_metrics(points, start):
    result = path_metrics(points, start, has_yaw=True)
    motions, phases, heading_curvature = [], [], []
    for a, b in zip(points, points[1:]):
        distance = math.dist(a[:2], b[:2])
        rotation = wrap(b[2] - a[2])
        if distance < 1e-8:
            if abs(rotation) < 1e-8:
                continue
            phase = "SPIN"
        else:
            mid_yaw = a[2] + rotation * .5
            dot = (b[0]-a[0])*math.cos(mid_yaw) + (b[1]-a[1])*math.sin(mid_yaw)
            phase = "FORWARD" if dot >= 0 else "REVERSE"
            heading_curvature.append(abs(rotation) / distance)
            motions.append(phase)
        if not phases or phases[-1]["phase"] != phase:
            phases.append({"phase": phase, "segments": 0, "length_m": 0., "yaw_change_rad": 0.})
        phases[-1]["segments"] += 1
        phases[-1]["length_m"] += distance
        phases[-1]["yaw_change_rad"] += rotation
    result.update(motion_phases=phases,
                  spin_segments=sum(p["segments"] for p in phases if p["phase"] == "SPIN"),
                  reverse_edges=sum(p == "REVERSE" for p in motions),
                  direction_changes=sum(a != b for a, b in zip(motions, motions[1:])),
                  pose_yaw_curvature_abs_per_m=stats(heading_curvature),
                  polyline_curvature_note="Legacy XY curvature includes intentional cusp reversals; phase/body-yaw metrics preserve same-XY spins.")
    return result


def diffdrive_command_metrics(commands, duration):
    result = command_metrics(commands, duration)
    seconds, phases = collections.Counter(), collections.Counter()
    for index, row in enumerate(commands):
        end = commands[index+1]["t"] if index+1 < len(commands) else duration
        dt = min(.25, max(0., end-row["t"]))
        v, w = row["speed"], row["yaw_rate"]
        motion = "REVERSE" if v < -.01 else "FORWARD" if v > .01 else "SPIN" if abs(w) > .01 else "ZERO"
        seconds[motion] += dt
        phases[row.get("phase") or "UNREPORTED"] += dt
    result["signed_motion_seconds"] = dict(seconds)
    result["reported_phase_seconds"] = dict(phases)
    result["interpretation"] = "Planned reverse/spin/cusp are permitted maneuvers; sign changes and rotation time alone are not failures."
    return result


def create_runner(args):
    import rclpy
    from geometry_msgs.msg import PointStamped, TwistStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Bool, Empty, String

    class Runner(Node):
        def __init__(self):
            super().__init__("hybrid_replay_probe")
            retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.terrain_pub = self.create_publisher(PointCloud2, "/far_pcd_terrain_adapter/terrain_cloud", retained)
            self.raw_pub = self.create_publisher(PointCloud2, "/go2_ground_nav/shared_obstacles", 1)
            self.odom_pub = self.create_publisher(Odometry, "/state_estimation", qos_profile_sensor_data)
            self.ready_pub = self.create_publisher(Bool, "/localization_ready", 10)
            self.goal_pub = self.create_publisher(PointStamped, "/go2_ground_nav/clicked_goal", 10)
            self.reset_pub = self.create_publisher(Empty, "/go2_ground_nav/reset_navigation", 10)
            self.create_subscription(NavPath, "/hybrid_astar/path", self.on_path, retained)
            self.create_subscription(OccupancyGrid, "/hybrid_astar/costmap", self.on_grid, retained)
            self.create_subscription(String, "/hybrid_astar/status", self.on_planner, 10)
            self.create_subscription(String, "/hybrid_astar/tracking_status", self.on_tracking, 10)
            self.create_subscription(TwistStamped, "/wheeled_nav/cmd_vel_raw", self.on_command, 10)
            self.pose = [0., 0., 0.]
            self.command = (0., 0.)
            self.command_time = 0.
            self.active = False
            self.scenario = {}
            self.commands, self.paths, self.events, self.trace = [], [], [], []
            self.path_times, self.command_ages, self.callback_gaps = [], [], []
            self.previous_tick = time.monotonic()
            self.last_cloud = self.last_terrain = 0.
            self.grid = None
            self.dynamic_start = None
            self.dynamic_removed = False
            self.start_time = 0.
            self.first_path_time = None
            self.tracking_state = ""
            self.tracking_phase = None
            self.tracking_payload = {}
            self.planner_goal_reached = False
            self.seen_maneuver = False
            self.reset_started = None
            self.reset_seen_planner = self.reset_seen_follower = False
            self.goal_stamp_ns = 0
            self.static_cloud = self.cloud([(i * .1, j * .1, 0., 0.)
                for i in range(-50, 81) for j in range(-50, 51)])
            self.create_timer(1. / args.rate, self.tick)

        def cloud(self, points):
            message = PointCloud2()
            message.header.frame_id = "map"
            message.header.stamp = self.get_clock().now().to_msg()
            message.height, message.width = 1, len(points)
            message.fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                              for i, name in enumerate(("x", "y", "z", "intensity"))]
            message.is_bigendian, message.is_dense = False, True
            message.point_step, message.row_step = 16, 16 * len(points)
            message.data = b"".join(struct.pack("<ffff", *p) for p in points)
            return message

        def elapsed(self):
            return time.monotonic() - self.start_time

        def on_command(self, message):
            now = time.monotonic()
            self.command = (message.twist.linear.x, message.twist.angular.z)
            self.command_time = now
            if self.active:
                age = self.get_clock().now().nanoseconds * 1e-9 - (message.header.stamp.sec + message.header.stamp.nanosec * 1e-9)
                self.command_ages.append(age)
                self.commands.append({"t": now - self.start_time, "speed": self.command[0],
                                      "yaw_rate": self.command[1], "source_age_s": age,
                                      "phase": self.tracking_phase,
                                      "direction": self.tracking_payload.get("direction"),
                                      "selected_lookahead": self.tracking_payload.get("selected_lookahead")})

        def on_path(self, message):
            if not self.active:
                return
            stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
            if stamp < self.goal_stamp_ns:
                return  # Ignore a retained path from the preceding case.
            t = self.elapsed()
            self.path_times.append(t)
            if not message.poses:
                self.events.append({"t": t, "source": "path", "state": "EMPTY_PATH"})
                return
            if self.first_path_time is None:
                self.first_path_time = t
            if self.paths and self.paths[-1]["stamp_ns"] == stamp:
                return
            points = []
            for row in message.poses:
                p, q = row.pose.position, row.pose.orientation
                heading = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
                points.append([p.x, p.y, heading])
            self.paths.append({"t": t, "stamp_ns": stamp, "base_pose": list(self.pose),
                               "metrics": diffdrive_path_metrics(points, self.pose), "points": points})

        def on_grid(self, message):
            self.grid = message

        def on_planner(self, message):
            if self.reset_started is not None and message.data.split()[0] == "IDLE_RESET":
                self.reset_seen_planner = True
            if self.active:
                if message.data.split()[0] == "GOAL_REACHED":
                    self.planner_goal_reached = True
                self.events.append({"t": self.elapsed(), "source": "planner", "state": message.data})

        def on_tracking(self, message):
            try:
                payload = json.loads(message.data)
            except json.JSONDecodeError:
                payload = {"state": message.data}
            self.tracking_state = payload.get("state", "")
            self.tracking_payload = payload
            self.tracking_phase = payload.get("phase")
            if self.active and self.tracking_phase in ("REVERSE", "SPIN", "CUSP_ALIGN", "CUSP_STOP", "SWITCH_BRAKE"):
                self.seen_maneuver = True
            if self.reset_started is not None and self.tracking_state in ("WAIT_NEW_PATH", "WAIT_PATH"):
                self.reset_seen_follower = True
            if self.active:
                self.events.append({"t": self.elapsed(), "source": "follower", **payload})

        def cell(self):
            if self.grid is None:
                return None
            info = self.grid.info
            x = math.floor((self.pose[0] - info.origin.position.x) / info.resolution)
            y = math.floor((self.pose[1] - info.origin.position.y) / info.resolution)
            if not 0 <= x < info.width or not 0 <= y < info.height:
                return -1
            return self.grid.data[y * info.width + x]

        def obstacle_points(self, now):
            if self.scenario.get("obstacle"):
                return rectangle_points(1.8, 2.2, -.65, .65)
            if self.scenario.get("dynamic") and self.active:
                if self.dynamic_start is None and self.pose[0] > .7:
                    self.dynamic_start = now
                    self.events.append({"t": self.elapsed(), "source": "scene", "state": "OBSTACLE_INSERTED"})
                if self.dynamic_start is not None and now - self.dynamic_start < 5.:
                    return rectangle_points(2.2, 2.4, -.65, .65)
                if self.dynamic_start is not None and not self.dynamic_removed:
                    self.dynamic_removed = True
                    self.events.append({"t": self.elapsed(), "source": "scene", "state": "OBSTACLE_REMOVED"})
            return []

        def tick(self):
            now = time.monotonic()
            elapsed = now - self.previous_tick
            self.previous_tick = now
            if self.active:
                self.callback_gaps.append(elapsed)
                # Missing commands are explicitly accounted for; never integrate an
                # indefinitely retained command while the external process is gone.
                v, w = self.command if now - self.command_time <= args.command_hold else (0., 0.)
                omega = w * (args.yaw_ratio_left if w >= 0 else args.yaw_ratio_right)
                dt = min(elapsed, .1)
                start_pose = list(self.pose)
                self.pose = advance_exact(self.pose, args.linear_scale * v, omega, dt)
                self.trace.append({"t": self.elapsed(), "pose": list(self.pose),
                                   "start_pose": start_pose,
                                   "integrated_speed": args.linear_scale * v, "integrated_yaw_rate": omega,
                                   "phase": self.tracking_phase,
                                   "direction": self.tracking_payload.get("direction"),
                                   "selected_lookahead": self.tracking_payload.get("selected_lookahead"),
                                   "grid_cell": self.cell(), "command_age_s": now - self.command_time,
                                   "integrated_dt_s": dt, "wall_dt_s": elapsed})
            message = Odometry()
            message.header.frame_id, message.child_frame_id = "map", "aft_mapped"
            message.header.stamp = self.get_clock().now().to_msg()
            c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
            message.pose.pose.position.x = self.pose[0] + c*.30 - s*.20
            message.pose.pose.position.y = self.pose[1] + s*.30 + c*.20
            message.pose.pose.position.z = .85
            message.pose.pose.orientation.z, message.pose.pose.orientation.w = math.sin(self.pose[2]/2), math.cos(self.pose[2]/2)
            self.odom_pub.publish(message)
            self.ready_pub.publish(Bool(data=True))
            if now - self.last_cloud >= .1:
                self.raw_pub.publish(self.cloud(self.obstacle_points(now)))
                self.last_cloud = now
            if now - self.last_terrain >= 2.:
                self.static_cloud.header.stamp = self.get_clock().now().to_msg()
                self.terrain_pub.publish(self.static_cloud)
                self.last_terrain = now

        def spin_for(self, seconds):
            end = time.monotonic() + seconds
            while rclpy.ok() and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=.02)

        def run_case(self, name):
            self.active = False
            self.scenario = CASES[name]
            self.pose = list(self.scenario["start"])
            self.command = (0., 0.)
            self.dynamic_start, self.dynamic_removed = None, False
            self.tracking_state = ""
            self.tracking_phase = None
            self.tracking_payload = {}
            self.planner_goal_reached = False
            self.seen_maneuver = False
            self.reset_seen_planner = self.reset_seen_follower = False
            self.reset_started = time.monotonic()
            self.reset_pub.publish(Empty())
            self.spin_for(args.warmup)
            # A fixed sleep alone cannot order reset and goal callbacks while an
            # old synchronous plan is running. Observe both reset outcomes first.
            while (rclpy.ok() and not (self.reset_seen_planner and self.reset_seen_follower)
                   and time.monotonic() - self.reset_started < args.reset_timeout):
                rclpy.spin_once(self, timeout_sec=.02)
            reset_wait = time.monotonic() - self.reset_started
            reset_acknowledged = self.reset_seen_planner and self.reset_seen_follower
            self.reset_started = None
            self.commands, self.paths, self.events, self.trace = [], [], [], []
            self.path_times, self.command_ages, self.callback_gaps = [], [], []
            self.first_path_time = None
            self.start_time = time.monotonic()
            self.command, self.command_time = (0., 0.), 0.
            self.active = reset_acknowledged
            goal = PointStamped()
            goal.header.frame_id = "map"
            goal_time = self.get_clock().now()
            self.goal_stamp_ns = goal_time.nanoseconds
            goal.header.stamp = goal_time.to_msg()
            goal.point.x, goal.point.y = self.scenario["goal"]
            if reset_acknowledged:
                self.goal_pub.publish(goal)
            outcome = "TIME_LIMIT" if reset_acknowledged else "RESET_ACK_TIMEOUT"
            evidence, stopped_since = None, None
            while reset_acknowledged and rclpy.ok() and self.elapsed() < args.timeout:
                rclpy.spin_once(self, timeout_sec=.02)
                distance = math.dist(self.pose[:2], self.scenario["goal"])
                fresh = time.monotonic() - self.command_time <= args.command_hold
                stopped = fresh and max(abs(v) for v in self.command) <= .01
                if stopped and distance <= args.goal_tolerance:
                    stopped_since = stopped_since or time.monotonic()
                else:
                    stopped_since = None
                stopped_seconds = time.monotonic() - stopped_since if stopped_since is not None else 0.
                evidence = arrival_reason(distance, self.tracking_state, stopped_seconds, args.goal_tolerance,
                                          self.planner_goal_reached, self.tracking_phase,
                                          require_terminal=not args.legacy_geometric_arrival or self.seen_maneuver)
                if evidence is not None and self.first_path_time is not None:
                    outcome = "IDEAL_MODEL_GOAL_REACHED"
                    break
            duration = self.elapsed()
            self.active = False
            # Reset once at the next case's beginning, with acknowledgements;
            # two pending resets on different callback queues can erase its goal.
            counts = collections.Counter(e["state"].split()[0] for e in self.events if e["source"] == "planner")
            planning_ms = []
            for event in self.events:
                if event["source"] == "planner":
                    match = re.search(r"plan_ms=([0-9.eE+-]+)", event["state"])
                    if match:
                        planning_ms.append(float(match.group(1)))
            gaps = [b["t"] - a["t"] for a, b in zip(self.commands, self.commands[1:])]
            path_gaps = [b - a for a, b in zip(self.path_times, self.path_times[1:])]
            result = {"case": name, "outcome": outcome, "duration_s": duration,
                      "arrival_evidence": evidence, "goal_tolerance_m": args.goal_tolerance,
                      "reset_wait_s": reset_wait,
                      "reset_acknowledgements": {"planner": self.reset_seen_planner, "follower": self.reset_seen_follower},
                      "start": self.scenario["start"], "goal": self.scenario["goal"],
                      "final_pose": self.pose, "goal_distance_m": math.dist(self.pose[:2], self.scenario["goal"]),
                      "first_path_latency_s": self.first_path_time,
                      "path_publications": len(self.path_times), "unique_paths": len(self.paths),
                      "path_replacements": max(0, len(self.paths) - 1),
                      "command_metrics": diffdrive_command_metrics(self.commands, duration),
                      "planner_goal_reached_observed": self.planner_goal_reached,
                      "maneuver_phase_observed": self.seen_maneuver,
                      "command_message_gap_s": stats(gaps), "command_source_age_s": stats(self.command_ages),
                      "path_publication_gap_s": stats(path_gaps), "simulation_callback_gap_s": stats(self.callback_gaps),
                      "simulation_unintegrated_wall_seconds": sum(r["wall_dt_s"] - r["integrated_dt_s"] for r in self.trace),
                      "occupied_cell_samples": sum(r["grid_cell"] is not None and r["grid_cell"] >= 100 for r in self.trace),
                      "unknown_cell_samples": sum(r["grid_cell"] == -1 for r in self.trace),
                      "planner_status_counts": dict(counts), "planner_reported_ms": stats(planning_ms),
                      "last_tracking_state": self.tracking_state,
                      "paths": self.paths, "commands": self.commands, "events": self.events, "trace": self.trace}
            write_json(args.output / (name + ".json"), result)
            summary = {k: v for k, v in result.items() if k not in ("paths", "commands", "events", "trace")}
            print(json.dumps(summary, ensure_ascii=False), flush=True)
            return summary

    return rclpy, Runner()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=[*CASES, "all"], default="all")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--domain-id", type=int, default=int(os.environ.get("ROS_DOMAIN_ID", "117")))
    parser.add_argument("--timeout", type=float, default=35., help="Wall seconds per case")
    parser.add_argument("--warmup", type=float, default=1.5)
    parser.add_argument("--reset-timeout", type=float, default=15., help="Maximum wait for prior-goal reset acknowledgement")
    parser.add_argument("--goal-tolerance", type=float, default=.25, help="Geometric arrival tolerance; stopped commands also required without GOAL_REACHED")
    parser.add_argument("--legacy-geometric-arrival", action="store_true", help="Permit old position+stopped fallback only when no reverse/spin/cusp phase was observed")
    parser.add_argument("--rate", type=float, default=50.)
    parser.add_argument("--yaw-ratio-left", type=float, default=2.8)
    parser.add_argument("--yaw-ratio-right", type=float, default=2.4)
    parser.add_argument("--linear-scale", type=float, default=1., help="Ideal-model scale; no measured drivetrain calibration implied")
    parser.add_argument("--command-hold", type=float, default=.3, help="Maximum simulator retention of a received command")
    args = parser.parse_args()
    if min(args.timeout, args.warmup, args.rate, args.yaw_ratio_left, args.yaw_ratio_right,
           args.linear_scale, args.command_hold, args.reset_timeout, args.goal_tolerance) <= 0:
        parser.error("Timing and model parameters must be positive")
    os.environ["ROS_DOMAIN_ID"] = str(args.domain_id)
    args.output.mkdir(parents=True, exist_ok=True)
    import rclpy
    rclpy.init(args=[])
    _, node = create_runner(args)
    results = []
    try:
        node.spin_for(args.warmup)
        for name in (CASES if args.case == "all" else [args.case]):
            results.append(node.run_case(name))
    finally:
        node.active = False
        if rclpy.ok():
            from std_msgs.msg import Empty
            node.reset_pub.publish(Empty())
            node.spin_for(.3)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        report = {"schema": "hybrid_ros_ideal_replay_v2", "domain_id": args.domain_id,
                  "method": "REAL_ROS_NODES_WITH_IDEAL_UNICYCLE_ODOMETRY_NOT_PHYSICAL_VALIDATION",
                  "limitations": ["No wheel slip, delay, mechanical model, sensor noise or actual vehicle is simulated.",
                                  "Linear and yaw command scales are model assumptions; they are not measured physical calibration.",
                                  "The floor and obstacles are synthetic and do not validate the complete A-scene map.",
                                  "Reported arrival and hesitation metrics apply only to this ideal closed loop."],
                  "model": {"linear_scale": args.linear_scale, "yaw_ratio_left": args.yaw_ratio_left,
                            "yaw_ratio_right": args.yaw_ratio_right, "command_hold_s": args.command_hold,
                            "integration": "exact constant-twist arc, signed speed preserved",
                            "arrival_requires_terminal_status": not args.legacy_geometric_arrival,
                            "sensor_offset_xy": [.30, .20], "support_grid": [-5, 8, -5, 5, .1]},
                  "cases": results}
        write_json(args.output / "summary.json", report)
    return 0 if results and all(r["outcome"] == "IDEAL_MODEL_GOAL_REACHED" for r in results) else 2


if __name__ == "__main__":
    raise SystemExit(main())
