#!/usr/bin/env python3
"""Headless kinematic integration test of the real PCD -> planner -> Sport chain.

No drivers or real robot are started. Sport is remapped AND DDS is restricted to
localhost in a private domain. Motion is integrated from serialized Sport Move
requests, not from the planner's raw command. This is not a leg/SLAM simulator.
"""
import argparse
import collections
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import time


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--install", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--profile", choices=("standard", "competition"), default="standard",
                        help="competition is an explicit contact-accepting geometry profile; not a real-robot footprint guarantee")
    parser.add_argument("--cases", default="open,turn,detour,near_front_detour,height_offset,height_search_boundary,dynamic,localization_loss,raw_dropout,publisher_conflict,stop_latch")
    parser.add_argument("--domain", type=int, default=187)
    parser.add_argument("--speedup", type=float, default=4.0)
    parser.add_argument("--parameter-template", type=Path,
                        help="Use recorded node parameters for a standard-policy binary comparison; only the generated map path changes")
    parser.add_argument("--legacy-sport-topic", action="store_true",
                        help="v7 baseline only: original Sport name, still localhost/private DDS")
    parser.add_argument("--xyz-goal-metric", action="store_true",
                        help="A/B regression only: restore legacy 3D stage/goal distance")
    parser.add_argument("--legacy-height-search", action="store_true",
                        help="A/B regression only: restore the erroneous 0.50 m floor-search cap")
    args = parser.parse_args()
    if not 166 <= args.domain <= 199 or not 1 <= args.speedup <= 5:
        parser.error("use a private domain 166..199 and speedup 1..5")
    if args.parameter_template and (args.profile != "standard" or
            args.xyz_goal_metric or args.legacy_height_search):
        parser.error("recorded parameter templates require standard profile without legacy parameter overrides")
    return args


ARGS = arguments()
os.environ.update(RMW_IMPLEMENTATION="rmw_fastrtps_cpp", ROS_LOCALHOST_ONLY="1",
                  ROS_DOMAIN_ID=str(ARGS.domain))
os.environ.pop("CYCLONEDDS_URI", None)

import rclpy
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Header, String
from std_msgs.msg import Int8
from std_srvs.srv import Trigger
from unitree_api.msg import Request
import yaml

SPORT_TOPIC = "/api/sport/request" if ARGS.legacy_sport_topic else "/simulation_only/sport_request"


def cloud(frame, points):
    fields = [PointField(name=name, offset=4 * i, datatype=7, count=1)
              for i, name in enumerate(("x", "y", "z", "intensity"))]
    return PointCloud2(header=Header(frame_id=frame), width=len(points), height=1,
                      fields=fields, point_step=16, row_step=16 * len(points),
                      is_dense=True, data=b"".join(struct.pack("<ffff", *p) for p in points))


def box_points(box):
    x0, x1, y0, y1 = box
    points = []
    for i in range(15):
        ratio = i / 14
        for z in (.35, .40, .45, .50, .55, .60, .65):
            for x, y in ((x0, y0 + ratio * (y1 - y0)),
                         (x1, y0 + ratio * (y1 - y0)),
                         (x0 + ratio * (x1 - x0), y0),
                         (x0 + ratio * (x1 - x0), y1)):
                points.append((x, y, z, z))
    return points


def box_clearance(x, y, boxes):
    return min((math.hypot(max(box[0] - x, 0., x - box[1]),
                           max(box[2] - y, 0., y - box[3])) for box in boxes),
               default=math.inf)


def flatten(mapping, prefix=""):
    result = {}
    for key, value in mapping.items():
        name = prefix + key
        if isinstance(value, dict):
            result.update(flatten(value, name + "."))
        else:
            result[name] = value
    return result


def advance_pose(x, y, yaw, velocity, elapsed):
    v, lateral, w = velocity
    if abs(w) < 1e-9:
        x += elapsed * (v * math.cos(yaw) - lateral * math.sin(yaw))
        y += elapsed * (v * math.sin(yaw) + lateral * math.cos(yaw))
    else:
        next_yaw = yaw + elapsed * w
        x += (v * (math.sin(next_yaw) - math.sin(yaw)) +
              lateral * (math.cos(next_yaw) - math.cos(yaw))) / w
        y += (v * (math.cos(yaw) - math.cos(next_yaw)) +
              lateral * (math.sin(next_yaw) - math.sin(yaw))) / w
    yaw = math.atan2(math.sin(yaw + elapsed * w), math.cos(yaw + elapsed * w))
    return x, y, yaw


def run_case(name):
    allowed = {"open", "turn", "detour", "near_front_detour", "dynamic", "localization_loss",
               "raw_dropout", "publisher_conflict", "stop_latch", "height_offset",
               "height_search_boundary", "corridor_100cm", "corridor_60cm", "rear_start",
               "close_front_stop", "close_front_recovery", "rear_blocked_recovery"}
    if name not in allowed:
        raise ValueError("unknown case " + name)
    directory = ARGS.output / name
    directory.mkdir(parents=True, exist_ok=True)
    ground_z = -.625 if name == "height_search_boundary" else 0.
    ground = [(i * .075, j * .075, ground_z, 0.)
              for i in range(-27, 81) for j in range(-40, 41)]
    extra_map_points = []
    if name == "height_search_boundary":
        # Reproduce the real sensor Z=-0.111 / supported floor Z=-0.625.
        # Include another supported surface BELOW the floor, a ceiling, and
        # isolated deeper outliers: selecting the global minimum must fail.
        extra_map_points = [(x, y, ground_z + dz, 0.) for x, y, _, _ in ground
                            for dz in (-1.5, 3.)]
        extra_map_points += [(.05, .05, -4., 0.), (1.05, .05, -4., 0.)]
    boxes = [(1.10, 1.50, -.45, .45)] if name == "detour" else []
    if name == "near_front_detour":
        boxes = [(.60, .80, -.08, .08)]
    if name in {"corridor_100cm", "corridor_60cm"}:
        half_width = .50 if name == "corridor_100cm" else .30
        boxes = [(-.6, 3.3, half_width, half_width + .20),
                 (-.6, 3.3, -half_width - .20, -half_width)]
    if name == "rear_start":
        boxes = [(-.34, -.26, .14, .22)]
    if name in {"close_front_stop", "close_front_recovery", "rear_blocked_recovery"}:
        # Identical front geometry in the historical stop fixture and the
        # competition recovery fixture. Retain the original obstacle.
        boxes = [(.16, .23, -.06, .06)]
    if name == "rear_blocked_recovery":
        # A reverse escape must not approach an existing rear intrusion.
        boxes.append((-.23, -.16, -.06, .06))
    expected_blocked = ARGS.profile == "standard" and name in {
        "corridor_60cm", "rear_start", "close_front_recovery"}
    expected_stop = name == "rear_blocked_recovery" or (
        name == "close_front_stop" and ARGS.profile == "standard")
    initial_overlap_recovery = ARGS.profile == "competition" and name in {
        "close_front_stop", "close_front_recovery"}
    obstacles = [p for box in boxes for p in box_points(box)]
    map_points = ground + obstacles + extra_map_points
    map_path = directory / "synthetic_map.pcd"
    with map_path.open("w") as stream:
        stream.write("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\n"
                     "SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n")
        stream.write("WIDTH %d\nHEIGHT 1\nPOINTS %d\nDATA ascii\n" %
                     (len(map_points), len(map_points)))
        for p in map_points:
            stream.write("%.5f %.5f %.5f %.5f\n" % p)
    adapter_share = Path(get_package_share_directory("far_pcd_terrain_adapter"))
    with (adapter_share / "config/far_pcd_terrain_adapter.yaml").open() as stream:
        adapter = flatten(yaml.safe_load(stream)["far_pcd_terrain_adapter"]["ros__parameters"])
    adapter.update({"map.pcd_path": str(map_path.resolve()), "map.publish_full_map": False,
                    "layer_tracking.sensor_offset_x": .22,
                    "layer_tracking.sensor_offset_y": 0.,
                    "layer_tracking.robot_ground_offset": .5,
                    "layer_tracking.search_below_min": .10,
                    "layer_tracking.search_below_max": .50,
                    "global_route.publish_guide_waypoint": False})
    # Read the actual entry's merged planner overrides, without starting launch.
    # The shared profile is used by the fixed launch and this regression.
    with (ARGS.install / "go2_ground_nav/share/go2_ground_nav/config/outdoor_ground_nav.yaml").open() as stream:
        defaults = yaml.safe_load(stream)
    planner = flatten(defaults["go2_grid_planner"]["ros__parameters"])
    profile = ARGS.install / "go2_ground_nav/share/go2_ground_nav/config/pcd_navigation_overrides.yaml"
    if profile.exists() and "v7_install" not in str(ARGS.install):
        with profile.open() as stream:
            overrides = yaml.safe_load(stream)
        planner.update(overrides["planner"])
        adapter.update(overrides["adapter"])
    else:
        planner.update({"grid.minimum_ground_hits": 1, "grid.inflation_radius": .35,
                        "grid.precise_inflation": True, "grid.slope_filter_radius": 1,
                        "grid.slope_filter_tolerance": .05, "raw.forward_max_x": .70,
                        "raw.forward_half_width": .30, "raw.turning_half_width": .28,
                        "raw.obstacle_hold_seconds": .35,
                        "global_route.path_topic": "/far_pcd_terrain_adapter/global_guide_path",
                        "global_route.static_terrain_topic": "/far_pcd_terrain_adapter/terrain_local_cloud",
                        "global_route.lookahead": 1.2})
    if ARGS.profile == "competition":
        competition_profile = ARGS.install / "go2_ground_nav/share/go2_ground_nav/config/pcd_competition_overrides.yaml"
        # Fail rather than silently showing a competition title over standard
        # configuration when an old install was selected.
        with competition_profile.open() as stream:
            competition_overrides = yaml.safe_load(stream)
        planner.update(competition_overrides["planner"])
        adapter.update(competition_overrides["adapter"])
    recorded_parameters = None
    if ARGS.parameter_template:
        with ARGS.parameter_template.open() as stream:
            recorded_parameters = yaml.safe_load(stream)
        adapter = dict(recorded_parameters["far_pcd_terrain_adapter"]["ros__parameters"])
        planner = dict(recorded_parameters["go2_grid_planner"]["ros__parameters"])
        adapter["map.pcd_path"] = str(map_path.resolve())
    collision_radius = float(planner["grid.inflation_radius"])
    coherent_profile_required = ARGS.profile == "competition" or (
        profile.exists() and "v7_install" not in str(ARGS.install))
    for radius_parameter in ("global_route.body_clearance_radius", "dynamic_obstacles.clearance_radius"):
        if coherent_profile_required and abs(float(adapter[radius_parameter]) - collision_radius) > 1e-9:
            raise ValueError(radius_parameter + " differs from local radius; simulation must use one coherent profile")
    if bool(planner.get("competition.enabled", False)) != (ARGS.profile == "competition"):
        raise ValueError("profile selection does not match competition.enabled")
    planner.update({"control.max_speed": .10, "control.max_yaw_rate": .20})
    if ARGS.xyz_goal_metric:
        adapter["global_route.planar_tracking"] = False
    if ARGS.legacy_height_search:
        adapter["layer_tracking.search_below_max"] = .50
    gate = {"enable_motion": True, "expected_existing_sport_publishers": 0,
            "max_speed": .10, "max_yaw_rate": .20}
    if recorded_parameters:
        gate = dict(recorded_parameters["go2_sport_command_gate"]["ros__parameters"])
    params = {"far_pcd_terrain_adapter": {"ros__parameters": adapter},
              "go2_grid_planner": {"ros__parameters": planner},
              "go2_sport_command_gate": {"ros__parameters": gate}}
    parameter_path = directory / "parameters.yaml"
    with parameter_path.open("w") as stream:
        yaml.safe_dump(params, stream)

    node = rclpy.create_node("isolated_navigation_kinematic_sim")
    # Refuse a domain already occupied by anything other than this harness.
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=.025)
    other_nodes = [n for n, ns in node.get_node_names_and_namespaces()
                   if n != node.get_name()]
    if other_nodes:
        node.destroy_node()
        raise RuntimeError("private simulation domain occupied: " + repr(other_nodes))
    odom_pub = node.create_publisher(Odometry, "/state_estimation", qos_profile_sensor_data)
    terrain_pub = node.create_publisher(PointCloud2, "/terrain_map", qos_profile_sensor_data)
    raw_pub = node.create_publisher(PointCloud2, "/utlidar/transformed_cloud", qos_profile_sensor_data)
    ready_pub = node.create_publisher(Bool, "/localization_ready", 10)
    click_pub = node.create_publisher(PointStamped, "/go2_ground_nav/clicked_goal", 10)
    stop_pub = node.create_publisher(Int8, "/stop", 10)
    reset_client = node.create_client(Trigger, "/go2_ground_nav/reset_stop_latch")
    conflict_publisher = None
    stop_sent, reset_future = False, None
    snapped_goal = []
    selected_ground_z_range = []
    selected_ground_correct = [True]
    statuses, status_counts = {}, collections.Counter()
    gate_counts = collections.Counter()
    request_counts = collections.Counter()
    velocity = [0., 0., 0.]
    last_request = [0.]
    visual_clock = [0.]
    visual_paths = {"global": [], "local": []}
    visual_grids = []

    def remember_path(key, message):
        visual_paths[key].append({"t": round(visual_clock[0], 4),
            "points": [[round(p.pose.position.x, 4), round(p.pose.position.y, 4)]
                       for p in message.poses]})

    def remember_grid(message):
        # Crop only the DISPLAY, never the grid used by the planner.
        resolution = message.info.resolution
        ox, oy = message.info.origin.position.x, message.info.origin.position.y
        width, height = message.info.width, message.info.height
        if resolution <= 0 or len(message.data) != width * height:
            return
        x0 = max(0, int(math.floor((-.8 - ox) / resolution)))
        y0 = max(0, int(math.floor((-1.6 - oy) / resolution)))
        x1 = min(width, int(math.ceil((3.6 - ox) / resolution)))
        y1 = min(height, int(math.ceil((1.6 - oy) / resolution)))
        if x1 <= x0 or y1 <= y0:
            return
        cells = ''.join('?' if message.data[y * width + x] < 0 else
                        ('#' if message.data[y * width + x] >= 50 else '.')
                        for y in range(y0, y1) for x in range(x0, x1))
        visual_grids.append({"t": round(visual_clock[0], 4), "resolution": resolution,
            "origin": [ox + x0 * resolution, oy + y0 * resolution],
            "width": x1 - x0, "height": y1 - y0, "cells": cells})

    def sport(message):
        api = message.header.identity.api_id
        request_counts[str(api)] += 1
        last_request[0] = time.monotonic()
        velocity[:] = [0., 0., 0.]
        if api == 1008:
            parameter = json.loads(message.parameter)
            velocity[:] = [parameter["x"], parameter["y"], parameter["z"]]

    subscriptions = [node.create_subscription(Request, SPORT_TOPIC, sport, 10)]
    subscriptions.append(node.create_subscription(NavPath,
        "/far_pcd_terrain_adapter/global_guide_path", lambda m: remember_path("global", m), 10))
    subscriptions.append(node.create_subscription(NavPath,
        "/go2_ground_nav/path", lambda m: remember_path("local", m), 10))
    subscriptions.append(node.create_subscription(OccupancyGrid,
        "/go2_ground_nav/grid", remember_grid, 10))
    subscriptions.append(node.create_subscription(
        PointStamped, "/far_pcd_terrain_adapter/final_goal",
        lambda msg: snapped_goal.__setitem__(slice(None), [msg.point.x, msg.point.y, msg.point.z]), 10))
    def selected_ground(message):
        if message.width * message.height == 0:
            return
        z_field = next(field for field in message.fields if field.name == "z")
        heights = [struct.unpack_from("<f", message.data,
                   row * message.row_step + column * message.point_step + z_field.offset)[0]
                   for row in range(message.height) for column in range(message.width)]
        selected_ground_z_range[:] = [min(heights), max(heights)]
        selected_ground_correct[0] &= all(abs(z - ground_z) <= .075 for z in heights)
    subscriptions.append(node.create_subscription(
        PointCloud2, "/far_pcd_terrain_adapter/selected_ground_debug", selected_ground, 10))
    for key, topic in {
        "planner": "/go2_ground_nav/status", "control": "/go2_ground_nav/control_status",
        "gate": "/go2_ground_nav/gate_status", "adapter": "/far_pcd_terrain_adapter/status",
        "click": "/go2_ground_nav/goal_click_status",
    }.items():
        subscriptions.append(node.create_subscription(
            String, topic, lambda message, key=key: statuses.update({key: message.data}), 10))
    processes, streams = [], []
    executables = [("adapter", Path(get_package_prefix("far_pcd_terrain_adapter")) /
                    "lib/far_pcd_terrain_adapter/far_pcd_terrain_adapter_node"),
                   ("planner", ARGS.install / "go2_ground_nav/lib/go2_ground_nav/go2_grid_planner"),
                   ("bridge", ARGS.install / "go2_ground_nav/lib/go2_ground_nav/go2_map_goal_bridge"),
                   ("gate", ARGS.install / "go2_ground_nav/lib/go2_ground_nav/go2_sport_command_gate")]
    for label, executable in executables:
        stream = (directory / (label + ".log")).open("w")
        streams.append(stream)
        processes.append(subprocess.Popen([str(executable.resolve()), "--ros-args",
                          "--params-file", str(parameter_path.resolve()), "-r",
                          "/api/sport/request:=" + SPORT_TOPIC], stdout=stream, stderr=subprocess.STDOUT))
    x, y, yaw = 0., 0., math.pi / 2 if name == "turn" else 0.
    sensor_z = ground_z + (.514 if name == "height_search_boundary" else
                           (.30 if name == "height_offset" else .5))
    goal = (2.5, 0.)
    terrain = cloud("map", ground + obstacles)
    started = previous = time.monotonic()
    sim_time = 0.
    clicked = False
    rows = []
    reached = False
    min_clearance = math.inf
    initial_clearance = box_clearance(x, y, boxes)
    initial_box_clearances = [box_clearance(x, y, [box]) for box in boxes]
    previous_recovery_box_clearances = list(initial_box_clearances)
    escaped_initial_collision = initial_clearance >= collision_radius - 1e-3
    recovery_exit_time = None
    recovery_monotonic_violations = 0
    recovery_new_overlap_samples = 0
    post_recovery_collision_samples = 0
    reverse_motion_samples = lateral_motion_samples = 0
    reverse_turning_samples = 0
    max_v = max_w = 0.
    fault_samples, moving_fault_samples = 0, 0
    stationary_since = None
    reason = "TIMEOUT"
    try:
        while sim_time < 180:
            current = time.monotonic()
            elapsed = min(.1, (current - previous) * ARGS.speedup)
            previous = current
            # Warm-up does not count toward test dynamics.
            if clicked:
                sim_time += elapsed
            visual_clock[0] = sim_time
            active_fault = name in {"localization_loss", "raw_dropout", "publisher_conflict", "stop_latch"} and 6 < sim_time < 18
            dynamic = box_points((.85, .95, -3., 3.)) if name == "dynamic" and 5 < sim_time < 17 else []
            if name == "publisher_conflict":
                if active_fault and conflict_publisher is None:
                    conflict_publisher = node.create_publisher(Request, SPORT_TOPIC, 10)
                elif not active_fault and conflict_publisher is not None:
                    node.destroy_publisher(conflict_publisher)
                    conflict_publisher = None
            if name == "stop_latch":
                if active_fault and not stop_sent:
                    stop_pub.publish(Int8(data=1))
                    stop_sent = True
                elif active_fault and sim_time > 10:
                    # A zero /stop must NOT clear the emergency latch.
                    stop_pub.publish(Int8(data=0))
                elif not active_fault and stop_sent and reset_future is None:
                    # Explicit reset is permitted only inside this fake-robot test.
                    reset_future = reset_client.call_async(Trigger.Request())
            if time.monotonic() - last_request[0] > .35:
                velocity[:] = [0., 0., 0.]
            v, lateral, w = velocity
            # Integrate serialized API output, not the planner's raw command.
            x, y, yaw = advance_pose(x, y, yaw, velocity, elapsed)
            max_v, max_w = max(max_v, math.hypot(v, lateral)), max(max_w, abs(w))
            current_clearance = box_clearance(x, y, boxes + ([(.85, .95, -3., 3.)] if dynamic else []))
            min_clearance = min(min_clearance, current_clearance)
            if initial_overlap_recovery:
                current_box_clearances = [box_clearance(x, y, [box]) for box in boxes]
                if not escaped_initial_collision:
                    for index, box_distance in enumerate(current_box_clearances):
                        if initial_box_clearances[index] < collision_radius - 1e-3:
                            recovery_monotonic_violations += int(
                                box_distance + 1e-5 < previous_recovery_box_clearances[index])
                        else:
                            recovery_new_overlap_samples += int(box_distance < collision_radius - 1e-3)
                    previous_recovery_box_clearances = current_box_clearances
                    if current_clearance >= collision_radius + 1e-3:
                        escaped_initial_collision = True
                        recovery_exit_time = sim_time
                else:
                    post_recovery_collision_samples += int(current_clearance < collision_radius - 1e-3)
            odom = Odometry(header=Header(frame_id="map"))
            odom.pose.pose.position.x = x + .22 * math.cos(yaw)
            odom.pose.pose.position.y = y + .22 * math.sin(yaw)
            odom.pose.pose.position.z = sensor_z
            odom.pose.pose.orientation.z = math.sin(yaw / 2)
            odom.pose.pose.orientation.w = math.cos(yaw / 2)
            odom_pub.publish(odom)
            ready_pub.publish(Bool(data=not (active_fault and name == "localization_loss")))
            terrain_pub.publish(cloud("map", ground + obstacles + dynamic) if dynamic else terrain)
            if not (active_fault and name == "raw_dropout"):
                # Transform map returns into the level sensor/body frame used by the planner.
                c, s = math.cos(yaw), math.sin(yaw)
                returns = []
                for ox, oy, oz, height in obstacles + dynamic:
                    dx, dy = ox - x, oy - y
                    if math.hypot(dx, dy) < 4:
                        returns.append((c * dx + s * dy - .22, -s * dx + c * dy, oz - sensor_z, 0.))
                raw_pub.publish(cloud("body", returns))
            for _ in range(12):
                rclpy.spin_once(node, timeout_sec=0.)
            if not ARGS.legacy_sport_topic and node.count_publishers("/api/sport/request") != 0:
                raise RuntimeError("unexpected unremapped Sport publisher in the isolated domain")
            if any(p.poll() is not None for p in processes):
                reason = "NODE_EXITED"
                break
            if not clicked and current - started > 2 and statuses.get("adapter", "").startswith("TERRAIN_READY"):
                click = PointStamped(header=Header(frame_id="map"))
                click.point.x, click.point.y = goal
                click_pub.publish(click)
                clicked = True
            if not clicked and current - started > 12:
                reason = "MAP_NOT_READY"
                break
            distance = math.hypot(x - goal[0], y - goal[1])
            moving = math.hypot(v, lateral) + abs(w) > .001
            if clicked:
                key = statuses.get("control", "NO_STATUS")
                status_counts[key] += 1
                gate_counts[statuses.get("gate", "NO_STATUS")] += 1
                rows.append([sim_time, current - started, x, y, yaw, v, w, distance,
                             key, statuses.get("gate", "NO_STATUS"), lateral])
                reverse_motion_samples += int(v < -.001)
                reverse_turning_samples += int(v < -.001 and (abs(w) > .001 or abs(lateral) > .001))
                lateral_motion_samples += int(abs(lateral) > .001)
                if (active_fault or dynamic) and sim_time > 9:
                    fault_samples += 1
                    moving_fault_samples += int(moving)
                if "global_route=GOAL_REACHED" in statuses.get("adapter", ""):
                    reached, reason = True, "GLOBAL_GOAL_REACHED"
                    break
                # Persistence is measured by production steady clocks (wall
                # time), not this accelerated world's time. Wait for expiry
                # plus a replan before declaring a post-obstacle deadlock.
                stall_after = 17 + 6 * ARGS.speedup + 8 if name == "dynamic" else 25
                if not moving and sim_time > stall_after and not active_fault and not dynamic:
                    stationary_since = stationary_since or current
                    if current - stationary_since > 4:
                        reason = "STALLED"
                        break
                else:
                    stationary_since = None
            time.sleep(.02)
        # Record steady terminal behavior; an arrival must also command a stop.
        terminal_stop = not reached
        if reached:
            end = time.monotonic() + .6
            previous = time.monotonic()
            while time.monotonic() < end:
                current = time.monotonic()
                elapsed = (current - previous) * ARGS.speedup
                sim_time += elapsed
                visual_clock[0] = sim_time
                x, y, yaw = advance_pose(x, y, yaw, velocity, elapsed)
                current_clearance = box_clearance(x, y, boxes)
                min_clearance = min(min_clearance, current_clearance)
                if initial_overlap_recovery and escaped_initial_collision:
                    post_recovery_collision_samples += int(current_clearance < collision_radius - 1e-3)
                previous = current
                odom.pose.pose.position.x = x + .22 * math.cos(yaw)
                odom.pose.pose.position.y = y + .22 * math.sin(yaw)
                odom.pose.pose.orientation.z = math.sin(yaw / 2)
                odom.pose.pose.orientation.w = math.cos(yaw / 2)
                odom_pub.publish(odom)
                ready_pub.publish(Bool(data=True))
                terrain_pub.publish(terrain)
                raw_pub.publish(cloud("body", []))
                rclpy.spin_once(node, timeout_sec=.02)
            terminal_stop = sum(abs(value) for value in velocity) < .001
            rows.append([sim_time, time.monotonic() - started, x, y, yaw,
                         velocity[0], velocity[2], math.hypot(x-goal[0], y-goal[1]),
                         statuses.get("control", "NO_STATUS"), statuses.get("gate", "NO_STATUS"), velocity[1]])
        snapped_error = math.hypot(x - snapped_goal[0], y - snapped_goal[1]) if snapped_goal else None
        recovery_geometry_passed = (initial_overlap_recovery and escaped_initial_collision
            and recovery_exit_time is not None and reverse_motion_samples > 0
            and reverse_turning_samples == 0 and recovery_monotonic_violations == 0
            and recovery_new_overlap_samples == 0 and post_recovery_collision_samples == 0
            and box_clearance(x, y, boxes) >= collision_radius - 1e-3)
        clearance_passed = recovery_geometry_passed if initial_overlap_recovery else min_clearance >= collision_radius - 1e-3
        navigation_passed = reached and terminal_stop and (
                  clearance_passed and moving_fault_samples == 0 and
                  max_v <= .100001 and max_w <= .200001 and
                  snapped_error is not None and snapped_error <= .300001 and
                  bool(selected_ground_z_range) and selected_ground_correct[0])
        blocking_observed = any(marker in status for status in statuses.values()
            for marker in ("NO_PATH", "START_NOT_TRAVERSABLE", "RAW_NEAR_FIELD_OBSTACLE",
                           "NO_TRAVERSABLE", "REJECTED", "RECOVERY_BLOCKED", "RECOVERY_LIMIT"))
        diagnostic_reproduced = (expected_blocked and reason == "STALLED" and not reached
            and max_v < 1e-6 and max_w < 1e-6 and blocking_observed
            and gate_counts.get("READY", 0) > 0
            and bool(selected_ground_z_range) and selected_ground_correct[0])
        collision_stop_passed = (expected_stop and reason == "STALLED" and not reached
            and max_v < 1e-6 and max_w < 1e-6 and blocking_observed
            and gate_counts.get("READY", 0) > 0
            and bool(selected_ground_z_range) and selected_ground_correct[0])
        expectation = ("stop_before_modeled_collision_NOT_navigation_success" if expected_stop else
                       "reproduce_blocked_start_NOT_navigation_success" if expected_blocked else "reach_and_stop")
        result = {"case": name, "passed": collision_stop_passed if expected_stop else
                      diagnostic_reproduced if expected_blocked else navigation_passed,
                  "expectation": expectation,
                  "profile": ARGS.profile,
                  "contact_accepted_by_user": ARGS.profile == "competition",
                  "collision_circle_radius_m": collision_radius,
                  "global_collision_circle_radius_m": float(adapter["global_route.body_clearance_radius"]),
                  "dynamic_collision_circle_radius_m": float(adapter["dynamic_obstacles.clearance_radius"]),
                  "modeled_collision_margin_m": min_clearance - collision_radius if boxes or name == "dynamic" else None,
                  "modeled_circle_overlap_observed": min_clearance < collision_radius - 1e-3,
                  "initial_obstacle_center_clearance_m": initial_clearance if boxes else None,
                  "initial_overlap_recovery_expected": initial_overlap_recovery,
                  "escaped_initial_collision_circle": escaped_initial_collision if initial_overlap_recovery else None,
                  "recovery_exit_sim_time_s": recovery_exit_time,
                  "recovery_monotonic_violations": recovery_monotonic_violations,
                  "recovery_new_overlap_samples": recovery_new_overlap_samples,
                  "post_recovery_collision_samples": post_recovery_collision_samples,
                  "recovery_geometry_passed": recovery_geometry_passed,
                  "reverse_motion_samples": reverse_motion_samples,
                  "reverse_turning_samples": reverse_turning_samples,
                  "lateral_motion_samples": lateral_motion_samples,
                  "recovery_control_sample_counts": {key: count for key, count in status_counts.items()
                      if any(marker in key for marker in ("RECOVERY", "ESCAPE", "DEPARTURE"))},
                  "physical_contact_observed": None,
                  "navigation_succeeded": navigation_passed,
                  "diagnostic_reproduced": diagnostic_reproduced,
                  "collision_stop_passed": collision_stop_passed,
                  "reason": reason, "reached": reached, "terminal_stop": terminal_stop,
                  "final_goal_error_m": math.hypot(x - goal[0], y - goal[1]),
                  "clicked_goal_xy": list(goal), "snapped_goal_xyz": snapped_goal,
                  "final_snapped_goal_error_m": snapped_error,
                  "final_body_pose": [x, y, yaw], "sim_time_s": sim_time,
                  "expected_ground_z": ground_z,
                  "sensor_to_expected_ground_m": sensor_z - ground_z,
                  "selected_ground_z_range": selected_ground_z_range,
                  "selected_ground_correct": selected_ground_correct[0],
                  "wall_time_s": time.monotonic() - started,
                  "min_obstacle_center_clearance_m": min_clearance if boxes or name == "dynamic" else None,
                  "maximum_speed_mps": max_v, "maximum_yaw_rate_radps": max_w,
                  "fault_samples": fault_samples, "moving_fault_samples": moving_fault_samples,
                  "sport_api_counts": dict(request_counts), "control_sample_counts": dict(status_counts),
                  "gate_sample_counts": dict(gate_counts),
                  "stop_latch_reset_success": reset_future.result().success
                      if reset_future is not None and reset_future.done() else None,
                  "last_statuses": statuses, "domain": ARGS.domain, "speedup": ARGS.speedup,
                  "sport_topic": SPORT_TOPIC, "install": str(ARGS.install.resolve()),
                  "executable_manifest": {label: {
                      "path": str(executable.resolve()),
                      "sha256": hashlib.sha256(executable.resolve().read_bytes()).hexdigest()}
                      for label, executable in executables},
                  "parameters_sha256": hashlib.sha256(parameter_path.read_bytes()).hexdigest(),
                  "parameter_template": str(ARGS.parameter_template.resolve()) if ARGS.parameter_template else None,
                  "parameter_template_sha256": hashlib.sha256(ARGS.parameter_template.read_bytes()).hexdigest()
                      if ARGS.parameter_template else None,
                  "simulator_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  "original_sport_publishers_at_end": node.count_publishers("/api/sport/request"),
                  "scope": "ideal-pose flat-ground 2D kinematics; real PCD adapter, goal bridge, planner, Sport gate"}
        with (directory / "trajectory.csv").open("w") as stream:
            writer = csv.writer(stream)
            writer.writerow(["sim_s", "wall_s", "x", "y", "yaw", "v", "w", "goal_error_m", "control", "gate", "lateral_v"])
            writer.writerows(rows)
        with (directory / "result.json").open("w") as stream:
            json.dump(result, stream, indent=2, ensure_ascii=False)
        visualization = {"case": name, "profile": ARGS.profile,
            "contact_accepted_by_user": ARGS.profile == "competition",
            "obstacles": boxes, "goal": goal,
            "collision_circle_radius_m": collision_radius,
            "grid_resolution_m": planner["grid.resolution"], "result": result,
            "frames": [{"t": row[0], "x": row[2], "y": row[3], "yaw": row[4],
                        "v": row[5], "w": row[6], "control": row[8], "gate": row[9], "vy": row[10]}
                       for row in rows],
            "paths": visual_paths, "grids": visual_grids,
            "note": "Recorded real ROS navigation outputs; ideal-pose 2D kinematics, NOT leg/SLAM simulation. Circle is current planner model, NOT measured robot footprint."}
        with (directory / "visualization.json").open("w") as stream:
            json.dump(visualization, stream, ensure_ascii=False, separators=(",", ":"))
        print(json.dumps(result, ensure_ascii=False), flush=True)
        return result
    finally:
        for process in processes:
            process.terminate()
        for process in processes:
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2)
        for stream in streams:
            stream.close()
        node.destroy_node()
        # Give DDS graph removal time before reusing this isolated domain.
        time.sleep(.6)


def main():
    ARGS.install = ARGS.install.resolve()
    ARGS.output = ARGS.output.resolve()
    rclpy.init()
    try:
        results = [run_case(name) for name in ARGS.cases.split(",")]
    finally:
        rclpy.shutdown()
    with (ARGS.output / "summary.json").open("w") as stream:
        json.dump(results, stream, indent=2, ensure_ascii=False)
    raise SystemExit(0 if all(result["passed"] for result in results) else 1)


if __name__ == "__main__":
    main()
