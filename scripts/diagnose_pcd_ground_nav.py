#!/usr/bin/env python3
"""Read-only snapshot of PCD route readiness and front-grid evidence.

Run after sourcing ROS Foxy and the navigation overlay. This tool never sends
goals or Go2 commands; it deliberately reports source evidence instead of
declaring a visible obstacle safe to ignore.
"""

import argparse
import math
import re
import time

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.srv import GetParameters
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String


TOPICS = {
    "/state_estimation": Odometry,
    "/state_estimation_local": Odometry,
    "/localization_ready": Bool,
    "/localization_status": String,
    "/far_pcd_terrain_adapter/status": String,
    "/go2_ground_nav/status": String,
    "/go2_ground_nav/control_status": String,
    "/go2_ground_nav/gate_status": String,
    "/go2_ground_nav/cmd_vel_raw": TwistStamped,
    "/go2_ground_nav/cmd_vel_gated": TwistStamped,
    "/go2_ground_nav/path": Path,
    "/far_pcd_terrain_adapter/global_guide_path": Path,
    "/go2_ground_nav/terrain_source_status": String,
    "/go2_ground_nav/goal_click_status": String,
    "/go2_ground_nav/grid": OccupancyGrid,
    "/terrain_map": PointCloud2,
    "/far_pcd_terrain_adapter/terrain_local_cloud": PointCloud2,
    "/far_pcd_terrain_adapter/surface_candidates_debug": PointCloud2,
}


def cloud_xyz_height(msg):
    fields = {field.name: field for field in msg.fields}
    if any(name not in fields or fields[name].datatype != 7
           for name in ("x", "y", "z", "intensity")):
        return None
    dtype = np.dtype({
        "names": ("x", "y", "z", "intensity"),
        "formats": ("<f4",) * 4,
        "offsets": tuple(fields[name].offset for name in
                         ("x", "y", "z", "intensity")),
        "itemsize": msg.point_step,
    })
    return np.ndarray(msg.width * msg.height, dtype=dtype, buffer=msg.data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--sensor-offset-x", type=float, default=0.22,
                        help="MID-360 forward offset from body center in metres")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("pcd_ground_nav_readonly_diagnostic")
    messages = {}
    subscriptions = []
    for topic, msg_type in TOPICS.items():
        qos = (QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
               if topic in ("/go2_ground_nav/goal_click_status",
                            "/far_pcd_terrain_adapter/surface_candidates_debug") else 10)
        subscriptions.append(node.create_subscription(
            msg_type, topic, lambda msg, name=topic: messages.__setitem__(name, msg), qos))
    end = time.monotonic() + max(1.0, args.duration)
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)

    if not messages:
        print("NO_NAVIGATION_TOPICS: no ROS data was received. Start the PCD shadow "
              "launch first, then run this script in a terminal with the same "
              "RMW_IMPLEMENTATION and ROS_DOMAIN_ID.")
        node.destroy_node()
        rclpy.shutdown()
        return

    def status(name):
        value = messages.get(name)
        return value.data if value is not None else "NO_MESSAGE"

    print("localization_ready:", status("/localization_ready"))
    print("localization_status:", status("/localization_status"))
    local_pose = messages.get("/state_estimation_local")
    source_floor = re.search(r"source_ground_base_z=([-+0-9.eE]+)",
                             status("/localization_status"))
    if local_pose is not None and source_floor:
        local_sensor_z = local_pose.pose.pose.position.z
        print("current_local_sensor_minus_initial_match_ground_m:",
              round(local_sensor_z - float(source_floor.group(1)), 3),
              "(historical match floor, NOT a current mounting-height measurement)")
    print("pcd_adapter_status:", status("/far_pcd_terrain_adapter/status"))
    print("planner_status:", status("/go2_ground_nav/status"))
    print("control_status:", status("/go2_ground_nav/control_status"))
    print("gate_status:", status("/go2_ground_nav/gate_status"))
    print("sport_graph publishers/subscribers:", node.count_publishers("/api/sport/request"),
          node.count_subscribers("/api/sport/request"))
    for topic in ("/go2_ground_nav/cmd_vel_raw", "/go2_ground_nav/cmd_vel_gated"):
        command = messages.get(topic)
        print(topic, "NO_MESSAGE" if command is None else {
            "vx": round(command.twist.linear.x, 4), "vy": round(command.twist.linear.y, 4),
            "wz": round(command.twist.angular.z, 4)})
    for topic in ("/far_pcd_terrain_adapter/global_guide_path", "/go2_ground_nav/path"):
        path = messages.get(topic)
        print(topic, "NO_MESSAGE" if path is None else "poses=" + str(len(path.poses)))
    print("fusion_status:", status("/go2_ground_nav/terrain_source_status"))
    print("last_goal_click:", status("/go2_ground_nav/goal_click_status"))
    surface_parameters = {}
    surface_client = node.create_client(GetParameters, "/far_pcd_terrain_adapter/get_parameters")
    if surface_client.wait_for_service(timeout_sec=0.5):
        request = GetParameters.Request()
        request.names = ["layer_tracking.robot_ground_offset", "layer_tracking.seed_xy_radius",
                         "layer_tracking.seed_z_tolerance", "layer_tracking.search_below_min",
                         "layer_tracking.search_below_max", "layer_tracking.sensor_offset_x",
                         "layer_tracking.sensor_offset_y"]
        future = surface_client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
        if future.done() and future.result() is not None:
            surface_parameters = {name: value.double_value for name, value in
                                  zip(request.names, future.result().values) if value.type == 3}
            print("pcd_surface_search_parameters:", surface_parameters)
    client = node.create_client(GetParameters, "/go2_grid_planner/get_parameters")
    if client.wait_for_service(timeout_sec=0.5):
        request = GetParameters.Request()
        request.names = ["global_route.path_topic", "global_route.static_terrain_topic"]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
        if future.done() and future.result() is not None:
            values = future.result().values
            print("planner_global_route_topics:",
                  tuple(value.string_value for value in values))
            if not all(value.string_value for value in values):
                print("WARNING: planner is in local-only mode; the PCD launch "
                      "parameters were not applied. Restart with the updated launch.")
        request.names = ["grid.resolution", "raw.forward_max_x", "raw.forward_half_width", "raw.turning_half_width",
                         "raw.obstacle_hold_seconds", "grid.inflation_radius",
                         "grid.precise_inflation", "grid.slope_filter_radius",
                         "grid.slope_filter_tolerance", "grid.max_step_height", "grid.max_slope"]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
        if future.done() and future.result() is not None:
            print("planner_near_field_parameters:", dict(zip(
                request.names, [value.double_value if value.type == 3 else
                                (value.bool_value if value.type == 1 else
                                 (value.integer_value if value.type == 2 else None))
                                for value in future.result().values])))
    odom = messages.get("/state_estimation")
    grid = messages.get("/go2_ground_nav/grid")
    if odom is None:
        print("No map-frame pose; front-grid analysis unavailable.")
        node.destroy_node()
        rclpy.shutdown()
        return
    pose = odom.pose.pose.position
    quat = odom.pose.pose.orientation
    yaw = math.atan2(2 * (quat.w * quat.z + quat.x * quat.y),
                     1 - 2 * (quat.y * quat.y + quat.z * quat.z))
    cosine, sine = math.cos(yaw), math.sin(yaw)
    robot_x = pose.x - args.sensor_offset_x * cosine
    robot_y = pose.y - args.sensor_offset_x * sine
    print("sensor_xyz:", tuple(round(v, 3) for v in (pose.x, pose.y, pose.z)),
          "robot_xy:", tuple(round(v, 3) for v in (robot_x, robot_y)),
          "yaw_deg:", round(math.degrees(yaw), 1))
    candidates = messages.get("/far_pcd_terrain_adapter/surface_candidates_debug")
    required = ("layer_tracking.robot_ground_offset", "layer_tracking.seed_xy_radius",
                "layer_tracking.seed_z_tolerance", "layer_tracking.search_below_min",
                "layer_tracking.search_below_max", "layer_tracking.sensor_offset_x",
                "layer_tracking.sensor_offset_y")
    if candidates is not None and all(key in surface_parameters for key in required):
        points = cloud_xyz_height(candidates)
        if points is not None:
            sx, sy = (surface_parameters["layer_tracking.sensor_offset_" + axis]
                      for axis in ("x", "y"))
            body_x = pose.x - cosine * sx + sine * sy
            body_y = pose.y - sine * sx - cosine * sy
            nearby = points[np.hypot(points["x"] - body_x, points["y"] - body_y) <=
                            surface_parameters["layer_tracking.seed_xy_radius"]]
            below = pose.z - nearby["z"]
            height_error = np.abs(below - surface_parameters["layer_tracking.robot_ground_offset"])
            admissible = ((below >= surface_parameters["layer_tracking.search_below_min"]) &
                          (below <= surface_parameters["layer_tracking.search_below_max"]) &
                          (height_error <= surface_parameters["layer_tracking.seed_z_tolerance"]))
            print("pcd_supported_seed_candidates: nearby=", len(nearby),
                  "height_admissible=", int(np.count_nonzero(admissible)))
            if len(nearby):
                nearest = int(np.argmin(height_error))
                print("supported_candidate_nearest_expected_height:", {
                    "z": round(float(nearby["z"][nearest]), 3),
                    "sensor_to_surface_m": round(float(below[nearest]), 3),
                    "passes_height_window": bool(admissible[nearest])},
                    "(diagnostic candidate, NOT the lowest PCD point)")
    seed = re.search(r"seed_ground_z=([-+0-9.eE]+)",
                     status("/far_pcd_terrain_adapter/status"))
    if seed:
        print("sensor_to_selected_pcd_ground_m:",
              round(pose.z - float(seed.group(1)), 3),
              "(verify against the measured installation height)")

    for name in ("/far_pcd_terrain_adapter/terrain_local_cloud", "/terrain_map"):
        cloud = messages.get(name)
        if cloud is None:
            print(name, "NO_MESSAGE")
            continue
        points = cloud_xyz_height(cloud)
        if points is None:
            print(name, "NO_XYZ_INTENSITY")
            continue
        dx, dy = points["x"] - robot_x, points["y"] - robot_y
        forward = dx * cosine + dy * sine
        lateral = -dx * sine + dy * cosine
        front = (forward >= 0.0) & (forward < 1.5) & (np.abs(lateral) < 0.5)
        height = points["intensity"]
        print(name, "total_points:", len(points),
              "front_ground_hits:", int(np.count_nonzero(front & (height >= 0) &
                                                          (height <= 0.10))),
              "front_obstacle_hits:", int(np.count_nonzero(front &
                                                            (height >= 0.30))))
        obstacles = front & (height >= 0.30)
        if np.any(obstacles):
            print("  front obstacle forward/lateral/height median:",
                  tuple(round(float(np.median(values[obstacles])), 3)
                        for values in (forward, lateral, height)))

    if grid is not None:
        cells = np.asarray(grid.data, dtype=np.int8).reshape(
            grid.info.height, grid.info.width)
        print("grid_total free/occupied/unknown:",
              *(int(np.count_nonzero(cells == value)) for value in (0, 100, -1)))
        print("front cells by distance, lateral -0.3/0/+0.3 m;",
              "0=free, 100=occupied, -1=unknown")
        for distance in (0.0, 0.25, 0.5, 0.75, 1.0, 1.5):
            row = []
            for lateral in (-0.3, 0.0, 0.3):
                x = robot_x + cosine * distance - sine * lateral
                y = robot_y + sine * distance + cosine * lateral
                ix = math.floor((x - grid.info.origin.position.x) /
                                grid.info.resolution)
                iy = math.floor((y - grid.info.origin.position.y) /
                                grid.info.resolution)
                row.append(int(cells[iy, ix]) if
                           0 <= ix < grid.info.width and 0 <= iy < grid.info.height
                           else "outside")
            print("  ", distance, row)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
