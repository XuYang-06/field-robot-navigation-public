#!/usr/bin/env python3
"""Exercise an already running, isolated interactive PCD simulation, never hardware."""
import collections
import json
import math
import os
from pathlib import Path
import time

assert os.environ.get("RMW_IMPLEMENTATION") == "rmw_fastrtps_cpp"
assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
assert 166 <= int(os.environ.get("ROS_DOMAIN_ID", "0")) <= 199

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped, PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String, Bool


def main():
    rclpy.init()
    node = rclpy.create_node("interactive_pcd_private_smoke")
    messages, subs = {}, []
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for key, topic, typ, qos in (
            ("grid", "/go2_ground_nav/grid", OccupancyGrid, 10),
            ("odom", "/state_estimation", Odometry, qos_profile_sensor_data),
            ("ready", "/localization_ready", Bool, 10),
            ("full", "/far_pcd_terrain_adapter/full_map", PointCloud2, retained),
            ("route", "/far_pcd_terrain_adapter/global_guide_path", NavPath, retained)):
        subs.append(node.create_subscription(typ, topic,
                     lambda message, key=key: messages.update({key: message}), qos))
    for key, topic in (
            ("planner", "/go2_ground_nav/status"), ("control", "/go2_ground_nav/control_status"),
            ("gate", "/go2_ground_nav/gate_status"), ("adapter", "/far_pcd_terrain_adapter/status"),
            ("click", "/go2_ground_nav/goal_click_status")):
        subs.append(node.create_subscription(String, topic,
            lambda message, key=key: messages.update({key: message.data}), retained if key == "click" else 10))
    pose_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    goal_pub = node.create_publisher(PointStamped, "/go2_ground_nav/clicked_goal", 10)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.04)
            assert node.count_publishers("/api/sport/request") == 0

    try:
        spin(2)
        assert "full" in messages and "grid" in messages, repr(messages.keys())
        grid = messages["grid"]
        resolution, width = grid.info.resolution, grid.info.width
        ox, oy = grid.info.origin.position.x, grid.info.origin.position.y
        free = [(math.hypot(ox+(i % width+.5)*resolution, oy+(i // width+.5)*resolution), i)
                for i, value in enumerate(grid.data) if value == 0]
        _, initial = min(free)
        initial_xy = [ox+(initial % width+.5)*resolution, oy+(initial // width+.5)*resolution]
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = "map"
        pose.pose.pose.position.x, pose.pose.pose.position.y = initial_xy
        pose.pose.pose.orientation.w = 1.
        pose_pub.publish(pose)
        spin(1.5)
        assert messages["ready"].data, repr(messages.get("adapter"))
        grid = messages["grid"]
        resolution, width, height = grid.info.resolution, grid.info.width, grid.info.height
        ox, oy = grid.info.origin.position.x, grid.info.origin.position.y
        sx, sy = int(math.floor((initial_xy[0]-ox)/resolution)), int(math.floor((initial_xy[1]-oy)/resolution))
        initial = sy*width+sx
        queue, visited, candidates = collections.deque([initial]), {initial}, []
        while queue:
            index = queue.popleft()
            x, y = index % width, index // width
            wx, wy = ox+(x+.5)*resolution, oy+(y+.5)*resolution
            distance = math.hypot(wx-initial_xy[0], wy-initial_xy[1])
            if .9 <= distance <= 1.25:
                candidates.append((abs(wy-initial_xy[1])+.1*abs(distance-1.)+
                                   (0 if wx > initial_xy[0] else 2), wx, wy))
            if distance > 1.5:
                continue
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                xx, yy = x+dx, y+dy
                neighbour = yy*width+xx
                if (0 <= xx < width and 0 <= yy < height and neighbour not in visited and
                        grid.data[neighbour] == 0):
                    visited.add(neighbour)
                    queue.append(neighbour)
        assert candidates, "No connected 1 m goal"
        _, gx, gy = min(candidates)
        goal = PointStamped()
        goal.header.frame_id = "map"
        goal.point.x, goal.point.y = gx, gy
        goal_pub.publish(goal)
        print("PCD interactive test: initial=", initial_xy, "goal=", [gx, gy], flush=True)
        print("full map display points=", messages["full"].width, "original Sport publishers=0", flush=True)
        started, reported = time.monotonic(), 0.
        max_displacement, max_route_nodes = 0., 0
        while time.monotonic()-started < 55:
            spin(.2)
            odom = messages["odom"].pose.pose
            q = odom.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            bx, by = odom.position.x-.22*math.cos(yaw), odom.position.y-.22*math.sin(yaw)
            max_displacement = max(max_displacement, math.hypot(bx-initial_xy[0], by-initial_xy[1]))
            if "route" in messages:
                max_route_nodes = max(max_route_nodes, len(messages["route"].poses))
            if time.monotonic()-started > reported+5:
                reported += 5
                print("body=", [round(bx, 3), round(by, 3)], "control=", messages.get("control"), flush=True)
            if "global_route=GOAL_REACHED" in messages.get("adapter", ""):
                break
        reached = "global_route=GOAL_REACHED" in messages.get("adapter", "")
        report = {"scope": "private localhost RViz-interface smoke on real project PCD",
                  "initial_body_xy": initial_xy, "goal_xy": [gx, gy], "reached": reached,
                  "max_body_displacement_m": max_displacement, "max_global_route_nodes": max_route_nodes,
                  "full_map_display_points": messages["full"].width,
                  "original_sport_publishers": node.count_publishers("/api/sport/request"),
                  "last_statuses": {key: value for key, value in messages.items() if isinstance(value, str)}}
        print(json.dumps(report, ensure_ascii=False), flush=True)
        assert reached and max_displacement > .3 and max_route_nodes > 1
        print("PASS: actual PCD loaded, RViz initial-pose/goal interfaces, route, integrated movement and arrival", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
