#!/usr/bin/env python3
"""Exercise the real PCD simulation obstacle UI and perception/planning chain.

Run against an already started headless interactive simulation on localhost
domain 188 or the v10 validation domain 197. This test intentionally alters that isolated simulation's pose,
goal and obstacles, and leaves it paused with no added obstacles. No hardware
publisher, synthetic replacement map, or direct planner input is used.
"""
import collections
import json
import math
import os
import re
import time

import numpy as np

assert os.environ.get("RMW_IMPLEMENTATION") == "rmw_fastrtps_cpp"
assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
assert os.environ.get("ROS_DOMAIN_ID") in ("188", "197")

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import SetBool
from visualization_msgs.msg import InteractiveMarkerFeedback, MarkerArray


def xyz(message):
    if not message.width or not message.height:
        return np.empty((0, 3), dtype=np.float32)
    fields = {field.name: field for field in message.fields}
    endian = ">" if message.is_bigendian else "<"
    dtype = np.dtype({"names": ["x", "y", "z"],
                     "formats": [endian + "f4"] * 3,
                     "offsets": [fields[name].offset for name in ("x", "y", "z")],
                     "itemsize": message.point_step})
    points = np.ndarray((message.height, message.width), dtype=dtype,
                        buffer=message.data, strides=(message.row_step, message.point_step))
    return np.column_stack([points[name].ravel() for name in ("x", "y", "z")])


def cell(grid, x, y):
    ix = math.floor((x - grid.info.origin.position.x) / grid.info.resolution)
    iy = math.floor((y - grid.info.origin.position.y) / grid.info.resolution)
    if 0 <= ix < grid.info.width and 0 <= iy < grid.info.height:
        return iy * grid.info.width + ix
    return None


def world(grid, index):
    return (grid.info.origin.position.x + (index % grid.info.width + .5) * grid.info.resolution,
            grid.info.origin.position.y + (index // grid.info.width + .5) * grid.info.resolution)


def reachable(grid, initial, box=None, clearance_radius=.25):
    """Existing free cells, optionally excluding the box plus the actual planning radius."""
    visited, queue = {initial}, collections.deque([initial])
    while queue:
        index = queue.popleft()
        x, y = index % grid.info.width, index // grid.info.width
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            xx, yy = x + dx, y + dy
            other = yy * grid.info.width + xx
            if not (0 <= xx < grid.info.width and 0 <= yy < grid.info.height):
                continue
            if other in visited or grid.data[other] != 0:
                continue
            wx, wy = world(grid, other)
            exclusion = .22 + clearance_radius
            if box is not None and abs(wx - box[0]) < exclusion and abs(wy - box[1]) < exclusion:
                continue
            visited.add(other)
            queue.append(other)
    return visited


def route_clear(message, centre, half_width=.21):
    """Check complete segments against the physical box, not only path vertices."""
    points = [(pose.pose.position.x, pose.pose.position.y) for pose in message.poses]
    if len(points) < 2:
        return False
    for first, second in zip(points, points[1:]):
        length = math.hypot(second[0] - first[0], second[1] - first[1])
        for t in np.linspace(0., 1., max(2, math.ceil(length / .02) + 1)):
            x = first[0] + t * (second[0] - first[0])
            y = first[1] + t * (second[1] - first[1])
            if abs(x - centre[0]) < half_width and abs(y - centre[1]) < half_width:
                return False
    return True


def main():
    rclpy.init()
    node = rclpy.create_node("pcd_dynamic_obstacle_private_integration")
    started = time.monotonic()
    messages, subscriptions, results = {}, [], {}
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for key, topic, typ, qos in (
            ("obstacles", "/simulation/obstacle_cloud", PointCloud2, qos_profile_sensor_data),
            ("terrain", "/terrain_map", PointCloud2, qos_profile_sensor_data),
            ("raw", "/utlidar/transformed_cloud", PointCloud2, qos_profile_sensor_data),
            ("odom", "/state_estimation", Odometry, qos_profile_sensor_data),
            ("grid", "/go2_ground_nav/grid", OccupancyGrid, 10),
            ("ready", "/localization_ready", Bool, 10),
            ("route", "/far_pcd_terrain_adapter/global_guide_path", Path, retained),
            ("full", "/far_pcd_terrain_adapter/full_map", PointCloud2, retained),
            ("robot", "/simulation/robot_markers", MarkerArray, retained),
            ("objects", "/simulation/obstacles/status", String, retained),
            ("adapter", "/far_pcd_terrain_adapter/status", String, 10),
            ("control", "/go2_ground_nav/control_status", String, 10),
            ("click", "/go2_ground_nav/goal_click_status", String, retained)):
        subscriptions.append(node.create_subscription(typ, topic,
            lambda message, key=key: messages.update({key: message}), qos))
    add = node.create_publisher(PointStamped, "/simulation/obstacles/add", 10)
    remove = node.create_publisher(PointStamped, "/simulation/obstacles/remove", 10)
    clear = node.create_publisher(Empty, "/simulation/obstacles/clear", 10)
    feedback = node.create_publisher(InteractiveMarkerFeedback,
                                     "/simulation/obstacle_controls/feedback", 10)
    pose_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    goal_pub = node.create_publisher(PointStamped, "/go2_ground_nav/clicked_goal", 10)
    pause_client = node.create_client(SetBool, "/simulation/pause")

    def spin(seconds=.1):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            assert node.count_publishers("/api/sport/request") == 0
            assert time.monotonic() - started < 60., "60 s integration deadline exceeded"

    def wait(predicate, description, timeout=4.):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            spin(.04)
            if predicate():
                return
        state = {key: value.data for key, value in messages.items() if isinstance(value, String)}
        raise AssertionError(description + "; latest statuses=" + repr(state))

    def point(publisher, xy):
        message = PointStamped()
        message.header.frame_id = "map"
        message.header.stamp = node.get_clock().now().to_msg()
        message.point.x, message.point.y = map(float, xy)
        publisher.publish(message)

    def objects():
        return json.loads(messages["objects"].data)["objects"]

    def pause():
        assert pause_client.wait_for_service(timeout_sec=1.)
        future = pause_client.call_async(SetBool.Request(data=True))
        wait(future.done, "pause service timed out")
        assert future.result().success

    def centre_matches(xy):
        if "obstacles" not in messages:
            return False
        cloud = xyz(messages["obstacles"])
        return len(cloud) > 10 and np.linalg.norm(np.mean(cloud[:, :2], axis=0) - xy) < .08

    def obstacle_points_in(cloud, xy, floor):
        return ((np.abs(cloud[:, 0] - xy[0]) < .22) &
                (np.abs(cloud[:, 1] - xy[1]) < .22) & (cloud[:, 2] > floor + .3)).sum()

    def status_number(name):
        match = re.search(r"\b" + name + r"=(\d+)", messages.get("adapter", String()).data)
        return int(match[1]) if match else 0

    try:
        wait(lambda: all(key in messages for key in ("grid", "full", "objects", "obstacles", "robot")),
             "PCD or obstacle node missing", 8.)
        planning_radius = next(marker.scale.x / 2. for marker in messages["robot"].markers
                               if marker.ns == "sim_robot" and marker.id == 0)
        clear.publish(Empty())
        wait(lambda: len(objects()) == 0, "clear before test failed")
        grid = messages["grid"]
        _, initial = min((math.hypot(*world(grid, index)), index)
                         for index, value in enumerate(grid.data) if value == 0)
        start_xy = world(grid, initial)
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = "map"
        pose.pose.pose.position.x, pose.pose.pose.position.y = start_xy
        pose.pose.pose.orientation.w = 1.
        pose_pub.publish(pose)
        wait(lambda: "ready" in messages and messages["ready"].data, "initial pose not ready")
        spin(.4)
        pause()
        grid = messages["grid"]
        initial = cell(grid, *start_xy)
        connected = reachable(grid, initial)
        goal_candidates = []
        for index in connected:
            wx, wy = world(grid, index)
            distance = math.hypot(wx - start_xy[0], wy - start_xy[1])
            if 1.9 < distance < 2.6:
                goal_candidates.append((abs(wy - start_xy[1]) + abs(distance - 2.2), index))
        assert goal_candidates, "No connected 2 m route fixture in actual PCD"
        goal_index = min(goal_candidates)[1]
        goal_xy = world(grid, goal_index)
        point(goal_pub, goal_xy)
        wait(lambda: messages.get("click", String()).data.startswith("ACCEPTED"), "test goal rejected")
        pause()
        wait(lambda: "route" in messages and len(messages["route"].poses) > 2,
             "no baseline global route")
        baseline_route = messages["route"]
        choices = []
        for entry in baseline_route.poses:
            xy = (entry.pose.position.x, entry.pose.position.y)
            distance = math.hypot(xy[0] - start_xy[0], xy[1] - start_xy[1])
            if .85 < distance < 1.45 and math.hypot(xy[0] - goal_xy[0], xy[1] - goal_xy[1]) > .65:
                at = cell(grid, *xy)
                if at is not None and grid.data[at] == 0 and goal_index in reachable(
                        grid, initial, xy, planning_radius):
                    choices.append((abs(distance - 1.1), xy))
        assert choices, "No baseline-route obstacle placement with verified free detour"
        box_xy = min(choices)[1]
        assert not route_clear(baseline_route, box_xy), "baseline route must cross new obstacle"
        floor = messages["odom"].pose.pose.position.z - .5
        point(add, box_xy)
        wait(lambda: len(objects()) == 1 and centre_matches(box_xy), "add did not produce physical cloud")
        object_id = objects()[0]["id"]
        wait(lambda: obstacle_points_in(xyz(messages["terrain"]), box_xy, floor) > 10,
             "added box missing in terrain perception")
        wait(lambda: messages["grid"].data[cell(messages["grid"], *box_xy)] == 100,
             "free cell did not become occupied")
        wait(lambda: status_number("novel_observed") > 0 and status_number("active_novel_voxels") > 0,
             "PCD adapter failed to detect new obstacle", 5.)
        wait(lambda: status_number("dynamic_replans") > 0 and route_clear(messages["route"], box_xy),
             "global route did not replan around box despite a verified free detour", 7.)
        odom = messages["odom"].pose.pose
        q = odom.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        raw = xyz(messages["raw"])
        world_raw = np.column_stack((odom.position.x + math.cos(yaw)*raw[:, 0] - math.sin(yaw)*raw[:, 1],
                                     odom.position.y + math.sin(yaw)*raw[:, 0] + math.cos(yaw)*raw[:, 1],
                                     odom.position.z + raw[:, 2]))
        assert obstacle_points_in(world_raw, box_xy, floor) > 10, "box missing from body raw cloud"
        results["route"] = {"start": start_xy, "goal": goal_xy, "obstacle": box_xy,
                            "baseline_nodes": len(baseline_route.poses),
                            "detour_nodes": len(messages["route"].poses),
                            "new_observed": status_number("novel_observed"),
                            "successful_replans": status_number("dynamic_replans")}
        print("PASS: add -> map/body clouds -> occupied grid -> actual global detour", flush=True)

        moved_xy = min((abs(math.hypot(*world(grid, index)) - 1.5), world(grid, index))
                       for index in connected
                       if .9 < math.hypot(*world(grid, index)) < 2. and
                       math.hypot(world(grid, index)[0] - box_xy[0], world(grid, index)[1] - box_xy[1]) > .8)[1]
        event = InteractiveMarkerFeedback()
        event.header.frame_id = "map"
        event.client_id = "pcd_obstacle_integration"
        event.marker_name = object_id
        event.event_type = InteractiveMarkerFeedback.POSE_UPDATE
        event.pose.position.x, event.pose.position.y = moved_xy
        event.pose.position.z = float(objects()[0]["z"])
        event.pose.orientation.w = 1.
        # Foxy's native marker server initializes last_feedback at insertion
        # and applies its one-second different-client contention interval even
        # before the first real client. Let that standard interval elapse.
        spin(1.05)
        feedback.publish(event)
        wait(lambda: centre_matches(moved_xy), "drag feedback did not move physical cloud")
        assert obstacle_points_in(xyz(messages["obstacles"]), box_xy, floor) == 0
        results["drag"] = {"old": box_xy, "new": moved_xy, "old_obstacle_points": 0}
        print("PASS: InteractiveMarker pose feedback moves box and removes old cloud", flush=True)

        # Menu IDs are defined by pcd_sim_obstacles.py; stable UI protocol.
        event.event_type = InteractiveMarkerFeedback.MENU_SELECT
        event.menu_entry_id = 1
        feedback.publish(event)
        wait(lambda: objects()[0].get("motion_axis") == "x", "X oscillation menu did not activate")
        x_before = float(objects()[0]["x"])
        wait(lambda: abs(float(objects()[0]["x"]) - x_before) > .04,
             "active obstacle did not move with time", 3.)
        event.menu_entry_id = 3
        feedback.publish(event)
        wait(lambda: objects()[0].get("motion_axis") in (None, "", "none", "stopped"),
             "stop motion menu did not stop")
        stopped_x = float(objects()[0]["x"])
        spin(.6)
        assert abs(float(objects()[0]["x"]) - stopped_x) < .01
        results["oscillation"] = {"x_displacement_before_stop": stopped_x - x_before,
                                  "after_stop_displacement": float(objects()[0]["x"]) - stopped_x}
        print("PASS: menu enables time-varying physical obstacle and stop holds position", flush=True)

        event.menu_entry_id = 7
        feedback.publish(event)
        wait(lambda: abs(objects()[0]["size_x"] - .8) < .001 and
             abs(float(np.ptp(xyz(messages["obstacles"])[:, 0])) - .8) < .01,
             "resize menu changed marker but not actual obstacle point cloud")
        event.menu_entry_id = 6
        feedback.publish(event)
        wait(lambda: abs(objects()[0]["size_x"] - .4) < .001 and
             abs(float(np.ptp(xyz(messages["obstacles"])[:, 0])) - .4) < .01,
             "reset obstacle size failed")
        print("PASS: size menu changes physical cloud width and restores default size", flush=True)

        point(remove, (objects()[0]["x"], objects()[0]["y"]))
        wait(lambda: not objects() and messages["obstacles"].width == 0,
             "remove nearest failed or empty heartbeat absent")
        point(add, box_xy)
        wait(lambda: len(objects()) == 1, "first repeated add failed")
        point(add, moved_xy)
        wait(lambda: len(objects()) == 2, "second repeated add failed")
        event.marker_name = objects()[0]["id"]
        event.menu_entry_id = 4
        spin(1.05)
        feedback.publish(event)
        wait(lambda: len(objects()) == 1, "right-click delete menu failed")
        clear.publish(Empty())
        wait(lambda: not objects() and messages["obstacles"].width == 0, "clear all failed")
        wait(lambda: messages["grid"].data[cell(messages["grid"], *box_xy)] == 0,
             "removed obstacle left its originally free grid cell occupied", 4.)
        results["editing"] = {"remove_nearest": True, "multiple_objects": True,
                              "resize_cloud": True, "menu_delete": True,
                              "clear_all": True, "empty_heartbeat": True,
                              "original_cell_free_after_clear": True}
        results["elapsed_s"] = round(time.monotonic() - started, 3)
        results["planning_radius_m"] = planning_radius
        results["original_sport_publishers"] = node.count_publishers("/api/sport/request")
        print(json.dumps(results, ensure_ascii=False), flush=True)
        print("PASS: interactive PCD dynamic-obstacle integration", flush=True)
    finally:
        clear.publish(Empty())
        # Best effort test cleanup; process shutdown must not mask an assertion.
        if pause_client.service_is_ready():
            pause_client.call_async(SetBool.Request(data=True))
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=.02)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
