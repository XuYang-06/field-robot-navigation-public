#!/usr/bin/env python3
"""Inspect real FAR vs private FAR simulation without launching ROS processes.

Source the deployed overlay before running. Only launch argument declarations
and OpaqueFunction node construction are evaluated. No LaunchService, sensor,
Sport publisher or ROS node is created by this test.
"""

import importlib.util
import math
import os
from pathlib import Path
from unittest.mock import patch

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
)
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters


def effective_launch(filename, overrides=None):
    directory = Path(get_package_share_directory("vehicle_simulator")) / "launch"
    spec = importlib.util.spec_from_file_location("tested_far_real_launch", directory / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations.update(overrides or {})
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    actions = []
    for action in description.entities:
        actions.extend(action.execute(context) or [] if isinstance(action, OpaqueFunction) else [action])
    result = {}
    for action in actions:
        if not isinstance(action, Node):
            continue
        name = perform_substitutions(context, normalize_to_list_of_substitutions(action._Node__node_name))
        parameters = {}
        for entry in evaluate_parameters(context, action._Node__parameters):
            if isinstance(entry, dict):
                parameters.update(entry)
            elif name != "laserMapping":
                raise AssertionError("Unexpected parameter file for " + name)
        remaps = {perform_substitutions(context, source): perform_substitutions(context, target)
                  for source, target in action._Node__remappings}
        result[name] = {"parameters": parameters, "remaps": remaps}
    return result, actions, context


def verify_alignment(speed=.10, reverse_limit=1.0, sensor_offset=.22, height=.50, yaw_rate=.50):
    real, actions, context = effective_launch("system_real_robot_pcd_far_navigation.launch.py", {
        "maxSpeed": str(speed), "reverseDistanceLimit": str(reverse_limit),
        "maxYawRate": str(yaw_rate),
        "sensorOffsetX": str(sensor_offset), "robotGroundOffset": str(height), "start_rviz": "false",
    })
    simulation, _, _ = effective_launch("pcd_far_navigation_interactive_sim.launch.py", {
        "profile": "competition", "max_speed": str(speed), "reverse_distance_limit": str(reverse_limit),
        "max_yaw_rate": str(yaw_rate),
        "sensor_offset_x": str(sensor_offset), "robot_ground_offset": str(height), "start_rviz": "false",
    })
    assert set(real) == {
        "livox_mid360_adapter", "laserMapping", "ndt_initial_localizer",
        "far_pcd_terrain_adapter", "pcd_far_real_bridge", "far_planner",
        "go2_grid_planner", "go2_sport_command_gate", "pcd_ground_grid_rviz", "aftMappedToSensor",
    }, set(real)
    assert len([action for action in actions if isinstance(action, IncludeLaunchDescription)]) == 2
    assert len([action for action in actions if isinstance(action, RegisterEventHandler)]) == 2
    assert context.launch_configurations["use_sim_time"] == "false"
    planner = real["go2_grid_planner"]["parameters"]
    sim_planner = dict(simulation["go2_grid_planner"]["parameters"])
    sim_planner.pop("use_sim_time")
    assert planner == sim_planner, (planner, sim_planner)
    assert planner["competition.enabled"] is True
    assert planner["grid.inflation_radius"] == .25
    assert planner["grid.max_step_height"] == .10
    assert planner["grid.max_slope"] == .30
    assert planner["grid.slope_filter_radius"] == 2
    assert planner["global_route.path_topic"] == "/far_planner/global_path"
    assert planner["control.allow_reverse"] is True
    assert planner["control.reverse_distance_limit"] == reverse_limit
    assert planner["raw.turning_use_planning_radius"] is True
    assert math.isclose(planner["raw.forward_max_x"], max(.40, .25 + 1.2 * speed + .03))
    adapter = dict(real["far_pcd_terrain_adapter"]["parameters"])
    sim_adapter = dict(simulation["far_pcd_terrain_adapter"]["parameters"])
    # These describe input/display/time differences, not planning geometry.
    for mapping in (adapter, sim_adapter):
        for key in ("map.pcd_path", "map.publish_full_map", "dynamic_obstacles.persistence_sec", "use_sim_time"):
            mapping.pop(key, None)
    assert adapter == sim_adapter, (adapter, sim_adapter)
    assert adapter["layer_tracking.local_radius"] == 55.
    assert adapter["global_route.enabled"] is False
    assert adapter["dynamic_obstacles.enabled"] is False
    far = real["far_planner"]
    assert far["parameters"] == simulation["far_planner"]["parameters"]
    assert far["parameters"]["native_path_clearance"] == .25
    assert far["parameters"]["odom_sensor_offset_x"] == sensor_offset
    assert far["parameters"]["vehicle_height"] == height
    assert far["remaps"] == {
        "/odom_world": "/state_estimation", "/terrain_cloud": "/far_real/terrain_snapshot",
        "/terrain_local_cloud": "/terrain_map", "/scan_cloud": "/registered_scan",
    }
    assert real["laserMapping"]["remaps"]["/cloud_registered"] == "/registered_scan_local"
    assert real["laserMapping"]["remaps"]["/aft_mapped_to_init"] == "/state_estimation_local"
    sensor = real["livox_mid360_adapter"]["parameters"]
    assert sensor["input_cloud_topic"] == "/livox/lidar"
    assert sensor["input_imu_topic"] == "/livox/imu"
    assert sensor["zero_linear_acceleration_for_slam"] is False
    bridge = real["pcd_far_real_bridge"]["parameters"]
    assert bridge["planning_radius"] == .25
    assert bridge["robot_ground_offset"] == height
    assert bridge["sensor_offset_x"] == sensor_offset
    assert bridge["ready_topic"] == "/localization_ready"
    assert bridge["odom_topic"] == "/state_estimation"
    assert bridge["scan_topic"] == "/registered_scan"
    assert bridge["terrain_topic"] == "/terrain_map"
    assert bridge["terrain_snapshot_topic"] == "/far_real/terrain_snapshot"
    assert bridge["goal_input_topic"] == "/go2_ground_nav/clicked_goal"
    assert bridge["goal_output_topic"] == "/goal_point"
    gate = real["go2_sport_command_gate"]["parameters"]
    assert gate["enable_motion"] is False
    assert gate["expected_existing_sport_publishers"] == -1
    assert gate["max_speed"] == speed
    assert gate["publish_rate_hz"] == 50.0
    assert gate["max_yaw_rate"] == planner["control.max_yaw_rate"] == yaw_rate
    assert real["go2_sport_command_gate"]["remaps"] == {}
    assert simulation["go2_sport_command_gate"]["remaps"] == {
        "/api/sport/request": "/simulation_only/sport_request"}
    for name, node in real.items():
        assert "simulation" not in name and "sim_obstacles" not in name
        assert all("/simulation" not in topic and "/far_sim" not in topic
                   for pair in node["remaps"].items() for topic in pair)
    print("PASS: real/sim FAR parameters equal; real sensor inputs and guarded Sport retained; speed=", speed)


def verify_rviz():
    filename = Path(get_package_share_directory("vehicle_simulator")) / "rviz/pcd_far_navigation_real.rviz"
    with filename.open(encoding="utf-8") as source:
        manager = yaml.safe_load(source)["Visualization Manager"]
    assert manager["Global Options"]["Fixed Frame"] == "map"
    displays = manager["Displays"]
    topics = {display["Topic"]["Value"] for display in displays if isinstance(display.get("Topic"), dict)}
    assert {
        "/ndt_localizer/full_map", "/registered_scan", "/terrain_map", "/far_planner/global_path",
        "/viz_graph_topic", "/viz_contour_topic", "/go2_ground_nav/path", "/far_real/goal_markers",
        "/far_real/grid_markers", "/far_real/robot_markers", "/far_real/trajectory",
    } <= topics, topics
    assert not any("/simulation" in topic or "/far_sim" in topic for topic in topics)
    tools = {tool["Class"]: tool for tool in manager["Tools"]}
    assert tools["rviz_default_plugins/SetInitialPose"]["Topic"] == "/initialpose"
    assert tools["rviz_default_plugins/PublishPoint"]["Topic"] == "/go2_ground_nav/clicked_goal"
    print("PASS: real FAR RViz displays route/graph, live perception and initial-pose/goal tools")


def verify_acceleration_units():
    for filename in (
            "system_real_robot_pcd_ground_grid_navigation.launch.py",
            "system_real_robot_pcd_competition_navigation.launch.py",
            "system_real_robot_pcd_far_navigation.launch.py"):
        nodes, _, _ = effective_launch(filename, {"start_rviz": "false"})
        assert nodes["livox_mid360_adapter"]["parameters"]["zero_linear_acceleration_for_slam"] is False
        acc_norm = nodes["laserMapping"]["parameters"]["mapping.acc_norm"]
        assert acc_norm == 1.0, "Python Livox g input requires acc_norm=1.0: " + filename
        # The adapter preserves acceleration units; Point-LIO performs the
        # g-to-m/s² normalization once, including gravity at static startup.
        mean_acceleration_g = 1.0
        assert math.isclose(mean_acceleration_g * 9.81 / acc_norm, 9.81, abs_tol=1e-12)
    print("PASS: standard/competition/FAR Python MID-360 entries normalize g input once to m/s²")


def verify_real_speed_defaults():
    for filename, expected_speed in (
            ("system_real_robot_pcd_ground_grid_navigation.launch.py", .10),
            ("system_real_robot_pcd_competition_navigation.launch.py", .10),
            ("system_real_robot_pcd_far_navigation.launch.py", .50)):
        nodes, _, _ = effective_launch(filename, {"start_rviz": "false"})
        planner = nodes["go2_grid_planner"]["parameters"]
        gate = nodes["go2_sport_command_gate"]["parameters"]
        assert planner["control.max_speed"] == gate["max_speed"] == expected_speed
        expected_yaw = .50 if expected_speed == .50 else .20
        assert planner["control.max_yaw_rate"] == gate["max_yaw_rate"] == expected_yaw
        guard = nodes["ndt_initial_localizer"]["parameters"]
        assert guard["odometry_guard.max_translation_step"] == (1.0 if expected_speed == .50 else .80)
        assert guard["odometry_guard.enabled"] is True
        assert guard["odometry_guard.max_speed_mps"] == 3.0
        assert guard["odometry_guard.max_yaw_step_deg"] == 45.0
        assert guard["odometry_guard.max_yaw_rate_degps"] == 240.0
        assert guard["odometry_guard.require_monotonic_time"] is True
        if expected_speed == .50:
            assert math.isclose(planner["raw.forward_max_x"], .88, abs_tol=1e-9)
    print("PASS: only real FAR defaults to 0.50 m/s; standard/competition remain 0.10 m/s")


def main():
    environment = {"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp", "ROS_LOCALHOST_ONLY": "1", "ROS_DOMAIN_ID": "199"}
    with patch.dict(os.environ, environment), patch.object(
            Node, "execute", side_effect=AssertionError("Static test must not execute a ROS node")):
        verify_alignment()
        verify_alignment(speed=.20, reverse_limit=.60, sensor_offset=.28, height=.55, yaw_rate=.20)
        verify_alignment(speed=.50)
        verify_rviz()
        verify_acceleration_units()
        verify_real_speed_defaults()
    print("PASS: no process, real Sport publisher or ROS node executed")


if __name__ == "__main__":
    main()
