#!/usr/bin/env python3
"""Check live FAR route invalidation/replanning and arrival after removing a box.

Runs only against the existing localhost domain-188 PCD simulator. A real point
goal drives the actual planner/gate; this test never sends velocity commands.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Path as NavPath
from std_msgs.msg import String

from test_far_interactive_sim import FarFixture, cell_xy, choose_goal, require_private_domain


def lateral_distance(point, start, goal):
    dx, dy = goal[0]-start[0], goal[1]-start[1]
    return abs(dx*(point[1]-start[1])-dy*(point[0]-start[0]))/math.hypot(dx, dy)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=60.)
    args = parser.parse_args()
    require_private_domain()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    fixture = FarFixture(args.output)
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    obstacle_status, path_events = {}, []
    fixture.subs.append(fixture.node.create_subscription(String, "/simulation/obstacles/status",
        lambda msg: obstacle_status.update(json.loads(msg.data)), retained))
    fixture.subs.append(fixture.node.create_subscription(NavPath, "/far_planner/global_path",
        lambda msg: path_events.append((time.monotonic(), [(p.pose.position.x, p.pose.position.y)
                                                          for p in msg.poses])), retained))
    add = fixture.node.create_publisher(PointStamped, "/simulation/obstacles/add", 10)
    remove = fixture.node.create_publisher(PointStamped, "/simulation/obstacles/remove", 10)
    report = {"scope": "actual PCD + FAR global path + live editable box + actual fake gate motion",
              "domain": 188, "passed": False}
    box = None
    try:
        fixture.wait_for(lambda: all(key in fixture.messages for key in ("full", "grid", "body", "far"))
                         and "count" in obstacle_status, 25., "PCD simulator and obstacle source")
        if obstacle_status["count"] != 0:
            raise RuntimeError("Refusing to alter a scene with pre-existing user obstacles")
        report["parameters"] = fixture.read_parameters()
        grid = fixture.messages["grid"]
        free = [index for index, value in enumerate(grid.data) if value == 0]
        start = cell_xy(grid, min(free, key=lambda index: math.hypot(*cell_xy(grid, index))))
        goal = choose_goal(grid, start)
        fixture.set_pose(start, math.atan2(goal[1]-start[1], goal[0]-start[0]))
        fixture.wait_for(lambda: fixture.messages.get("far", "").startswith("IDLE"), 25., "rebuilt FAR graph")
        fixture.phase = "dynamic_cycle"
        sent = time.monotonic()
        point = PointStamped()
        point.header.frame_id = "map"
        point.header.stamp = fixture.node.get_clock().now().to_msg()
        point.point.x, point.point.y = goal
        fixture.goal_pub.publish(point)
        fixture.event("goal", start_xy=start, goal_xy=goal)
        fixture.wait_for(lambda: any(stamp >= sent and len(points) > 1 for stamp, points in path_events),
                         12., "initial FAR route")
        baseline = next(points for stamp, points in reversed(path_events) if stamp >= sent and len(points) > 1)
        box = ((start[0]+goal[0])*.5, (start[1]+goal[1])*.5)
        point = PointStamped()
        point.header.frame_id = "map"
        point.header.stamp = fixture.node.get_clock().now().to_msg()
        point.point.x, point.point.y = box
        added = time.monotonic()
        body_before_box = fixture.messages["body"][:2]
        add.publish(point)
        fixture.event("add_obstacle", xy=box)
        fixture.wait_for(lambda: obstacle_status.get("count") == 1, 4., "box insertion")
        fixture.spin(6.)
        body_with_box = fixture.messages["body"][:2]
        before_remove = time.monotonic()
        box_routes = [(stamp, points) for stamp, points in path_events if added+.5 <= stamp < before_remove]
        revoked = any(not points for _, points in box_routes)
        baseline_lateral = max(lateral_distance(p, start, goal) for p in baseline)
        detour_lateral = max((lateral_distance(p, start, goal) for _, pts in box_routes for p in pts), default=0.)
        changed = revoked or detour_lateral > baseline_lateral+.12
        report.update({"start_xy": start, "goal_xy": goal, "box_xy": box,
            "route_revoked_with_box": revoked,
            "baseline_max_lateral_m": baseline_lateral,
            "box_max_route_lateral_m": detour_lateral,
            "nonempty_detour_observed": detour_lateral > baseline_lateral+.12,
            "route_changed_with_box": changed,
            "body_movement_while_box_present_m": math.dist(body_before_box, body_with_box),
            "control_while_box_present": fixture.messages.get("control"),
            "far_while_box_present": fixture.messages.get("far")})
        remove.publish(point)
        fixture.event("remove_obstacle", xy=box)
        fixture.wait_for(lambda: obstacle_status.get("count") == 0, 4., "box removal")
        removed = time.monotonic()
        box = None
        fixture.wait_for(lambda: any(stamp >= before_remove and len(points) > 1 for stamp, points in path_events),
                         15., "FAR route restored after deletion")
        fixture.wait_for(lambda: any(stamp >= sent and fixture.goal_matches(text, goal)
                                    for stamp, text in fixture.reached_events), args.timeout, "arrival after box deletion")
        fixture.spin(1.)
        final = fixture.messages["body"][:2]
        end = time.monotonic()
        recent = [row for row in fixture.sport if row[0] > end-.45]
        stopped = bool(recent) and all(abs(row[3])+abs(row[4])+abs(row[5]) < 1e-5 for row in recent)
        actual_travel = sum(math.dist(a[2:4], b[2:4]) for a, b in zip(fixture.samples, fixture.samples[1:])
                            if a[0] >= sent and b[0] >= sent)
        commands = [row for row in fixture.sport if row[0] >= removed and abs(row[3]) > .001]
        report.update({"reached": True, "stopped": stopped, "final_body_xy": final,
                       "distance_to_clicked_goal_m": math.dist(final, goal),
                       "actual_travel_m": actual_travel,
                       "moving_gate_commands_after_delete": len(commands),
                       "net_movement_after_delete_m": math.dist(body_with_box, final)})
        report["passed"] = changed and stopped and actual_travel > .4 and len(commands) > 0 and math.dist(final, goal) < .65
        if not report["passed"]:
            raise RuntimeError("Dynamic route-change, actual-motion or arrival assertion failed")
    except Exception as error:
        report["error"] = str(error)
    finally:
        if box is not None:
            point = PointStamped()
            point.header.frame_id = "map"
            point.point.x, point.point.y = box
            remove.publish(point)
            fixture.spin(.5)
        report["real_sport_publishers"] = fixture.node.count_publishers("/api/sport/request")
        report["adapter_nonempty_astar_paths"] = fixture.adapter_nonempty_paths
        report["last_statuses"] = fixture.statuses()
        fixture.pause()
        fixture.save(report)
        print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
        fixture.node.destroy_node()
        rclpy.shutdown()
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
