#!/usr/bin/env python3
"""Inspect frozen-v10 and UI actions without executing nodes or publishers."""
import importlib.util
import os
from pathlib import Path
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

project = Path(__file__).resolve().parents[4]
filename = project / "src/bringup/vehicle_simulator/launch/pcd_v10_navigation_interactive_sim.launch.py"
spec = importlib.util.spec_from_file_location("v10_launch_test", filename)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

def nodes(profile="standard"):
    context = LaunchContext()
    context.launch_configurations.update(profile=profile, start_rviz="false")
    actions = []
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            actions.extend(action.execute(context) or [])
    result = {}
    for action in actions:
        if isinstance(action, Node):
            name = perform_substitutions(context, normalize_to_list_of_substitutions(action._Node__node_name))
            parameters = {}
            for values in evaluate_parameters(context, action._Node__parameters):
                parameters.update(values)
            remaps = {perform_substitutions(context, a): perform_substitutions(context, b)
                      for a, b in action._Node__remappings}
            result[name] = (perform_substitutions(context, action.cmd[0]), parameters, remaps)
    return result

with patch.object(Node, "execute", side_effect=AssertionError("No processes in parameter inspection")):
    actual = nodes()
    for name in ("far_pcd_terrain_adapter", "go2_grid_planner", "go2_map_goal_bridge", "go2_sport_command_gate"):
        assert ".deploy/pcd_ground_grid_v10_reference_install/" in actual[name][0], name
    assert "far_planner" not in actual
    planner = actual["go2_grid_planner"][1]
    adapter = actual["far_pcd_terrain_adapter"][1]
    simulator = actual["pcd_navigation_interactive_sim"][1]
    assert planner["grid.inflation_radius"] == adapter["global_route.body_clearance_radius"] == .35
    assert simulator["planning_radius"] == .35
    assert planner["raw.forward_max_x"] == .70 and planner["raw.forward_half_width"] == .30
    assert simulator["profile"] == "standard" and "v10" in simulator["algorithm_label"]
    assert simulator["simulation_speed"] == 3. and simulator["require_initial_pose"]
    assert adapter["dynamic_obstacles.persistence_sec"] == 6.
    assert adapter["map.publish_full_map"] is True
    assert actual["go2_sport_command_gate"][2] == {"/api/sport/request": "/simulation_only/sport_request"}
    try:
        nodes("competition")
    except RuntimeError as error:
        assert "Historical v10" in str(error)
    else:
        raise AssertionError("A historical v10 comparison must reject competition profile")
print("PASS: frozen v10 executables, recorded geometry, same interactive UI and fake-only Sport")
