#!/usr/bin/env python3
"""Evaluate FAR/legacy simulation launch actions; never start ROS or processes.

Source the v18 overlay before running. Only DeclareLaunchArgument and the
OpaqueFunction that *constructs* Node actions are evaluated. Node.execute is
patched to fail if accidentally called, and no LaunchService/rclpy is used.
"""
import importlib.util
import math
import os
from pathlib import Path
from unittest.mock import patch

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters


def effective_nodes(filename, profile, speed=.10):
    launch_directory = Path(get_package_share_directory("vehicle_simulator")) / "launch"
    spec = importlib.util.spec_from_file_location("far_parameter_regression_launch", launch_directory / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations.update({"profile": profile, "max_speed": str(speed),
                                          "start_rviz": "false"})
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    actions = []
    for action in description.entities:
        if isinstance(action, OpaqueFunction):
            actions.extend(action.execute(context) or [])
        elif isinstance(action, Node):
            actions.append(action)
    result = {}
    for action in actions:
        if not isinstance(action, Node):
            continue
        name = perform_substitutions(context, normalize_to_list_of_substitutions(action._Node__node_name))
        parameters = {}
        for values in evaluate_parameters(context, action._Node__parameters):
            if not isinstance(values, dict):
                raise AssertionError("Unexpected unevaluated parameter-file action for " + name)
            parameters.update(values)
        remaps = {perform_substitutions(context, source): perform_substitutions(context, target)
                  for source, target in action._Node__remappings}
        result[name] = {"parameters": parameters, "remaps": remaps}
    return result


def verify(profile, far_mode, speed=.10):
    filename = "pcd_far_navigation_interactive_sim.launch.py" if far_mode else "pcd_navigation_interactive_sim.launch.py"
    nodes = effective_nodes(filename, profile, speed)
    planner = nodes["go2_grid_planner"]["parameters"]
    adapter = nodes["far_pcd_terrain_adapter"]["parameters"]
    gate = nodes["go2_sport_command_gate"]["parameters"]
    simulator = nodes["pcd_navigation_interactive_sim"]["parameters"]
    radius = .25 if profile == "competition" else .35
    assert planner["grid.inflation_radius"] == simulator["planning_radius"] == radius
    assert adapter["global_route.body_clearance_radius"] == radius
    assert bool(planner.get("competition.enabled", False)) == (profile == "competition")
    assert planner["control.max_speed"] == gate["max_speed"] == simulator["max_speed"] == speed
    assert simulator["simulation_speed"] == 3.
    assert simulator["observation_radius"] == 4., "Complete FAR PCD must not broaden local perception"
    assert simulator["require_obstacle_source"] is True
    assert gate["enable_motion"] is True  # This gate is fake-only via the mandatory remap below.
    assert gate["expected_existing_sport_publishers"] == 0
    assert nodes["go2_sport_command_gate"]["remaps"] == {
        "/api/sport/request": "/simulation_only/sport_request"}
    assert adapter["global_route.publish_guide_waypoint"] is False
    assert planner["raw.forward_half_width"] == (.24 if profile == "competition" else .30)
    assert planner["raw.turning_half_width"] == .28
    base_nodes = {"pcd_sim_obstacles", "pcd_navigation_interactive_sim", "far_pcd_terrain_adapter",
                  "go2_grid_planner", "go2_sport_command_gate", "rviz2"}
    if far_mode:
        assert set(nodes) == base_nodes | {"far_planner", "pcd_far_sim_bridge"}
        far = nodes["far_planner"]["parameters"]
        assert planner["global_route.path_topic"] == "/far_planner/global_path"
        assert planner["grid.slope_filter_radius"] == 2
        assert planner["grid.max_slope"] == .30
        assert planner["grid.max_step_height"] == .10
        assert planner["control.allow_reverse"] is True
        assert planner["control.reverse_distance_limit"] == 1.0
        assert planner["raw.turning_use_planning_radius"] is True
        assert adapter["global_route.enabled"] is False
        assert adapter["dynamic_obstacles.enabled"] is False
        assert adapter["layer_tracking.local_radius"] == 55.
        assert far["terrain_snapshot_mode"] is True
        assert far["native_path_clearance"] == radius
        assert far["odom_sensor_offset_x"] == simulator["sensor_offset_x"] == .22
        assert far["vehicle_height"] == simulator["robot_ground_offset"] == .50
        assert nodes["far_planner"]["remaps"] == {
            "/odom_world": "/state_estimation",
            "/terrain_cloud": "/far_sim/terrain_snapshot",
            "/terrain_local_cloud": "/terrain_map",
            "/scan_cloud": "/simulation/observed_cloud"}
        expected_forward = max(.40, radius+.03+1.2*speed) if profile == "competition" else .70
        assert math.isclose(planner["raw.forward_max_x"], expected_forward, abs_tol=1e-9)
    else:
        assert set(nodes) == base_nodes | {"go2_map_goal_bridge"}
        assert planner["global_route.path_topic"] == "/far_pcd_terrain_adapter/global_guide_path"
        assert planner["grid.slope_filter_radius"] == 1
        assert planner.get("control.allow_reverse", False) is False
        assert planner.get("control.reverse_distance_limit", 0.0) == 0.0
        assert planner.get("raw.turning_use_planning_radius", False) is False
        assert adapter["global_route.enabled"] is True
        assert adapter["dynamic_obstacles.enabled"] is True
        assert planner["raw.forward_max_x"] == (.60 if profile == "competition" else .70)
    print("PASS:", "FAR" if far_mode else "legacy A*", profile,
          "radius=", radius, "speed=", speed, "forward=", planner["raw.forward_max_x"],
          "reverse=", planner.get("control.allow_reverse", False), "fake Sport remap verified")


def main():
    environment = {"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp", "ROS_LOCALHOST_ONLY": "1",
                   "ROS_DOMAIN_ID": "199"}
    with patch.dict(os.environ, environment), patch.object(
            Node, "execute", side_effect=AssertionError("This static test must not execute Node actions")):
        for far_mode in (True, False):
            for profile in ("competition", "standard"):
                verify(profile, far_mode)
        verify("competition", True, speed=.20)
        # The OpaqueFunction must reject bypassing the shell's DDS isolation.
        for key, invalid in (("ROS_DOMAIN_ID", "0"), ("ROS_LOCALHOST_ONLY", "0"),
                             ("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")):
            with patch.dict(os.environ, {key: invalid}):
                try:
                    effective_nodes("pcd_far_navigation_interactive_sim.launch.py", "competition")
                except RuntimeError:
                    pass
                else:
                    raise AssertionError("FAR launch accepted invalid isolation: " + key)
        print("PASS: private-isolation checks; no node or subprocess executed")


if __name__ == "__main__":
    main()
