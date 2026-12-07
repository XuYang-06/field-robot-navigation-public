#!/usr/bin/env python3
"""Inspect effective standard/competition Foxy launch defaults; launch no nodes."""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters


def effective_parameters(launch_path):
    spec = importlib.util.spec_from_file_location("tested_pcd_profile_launch", launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()
    context = LaunchContext()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    parameters = []
    for action in description.entities:
        if isinstance(action, Node):
            parameters.extend(entry for entry in evaluate_parameters(context, action._Node__parameters)
                              if isinstance(entry, dict))
    return (
        next(p for p in parameters if "global_route.path_topic" in p),
        next(p for p in parameters if "global_route.body_clearance_radius" in p),
        next(p for p in parameters if "expected_existing_sport_publishers" in p),
    )


def main():
    launch_directory = Path(get_package_share_directory("vehicle_simulator")) / "launch"
    for profile, launch_file, expected_radius in (
            ("standard", "system_real_robot_pcd_ground_grid_navigation.launch.py", .35),
            ("competition", "system_real_robot_pcd_competition_navigation.launch.py", .25)):
        planner, adapter, gate = effective_parameters(launch_directory / launch_file)
        assert planner["control.max_speed"] == gate["max_speed"] == .10
        assert planner["control.max_yaw_rate"] == gate["max_yaw_rate"] == .20
        assert gate["enable_motion"] is False
        assert gate["expected_existing_sport_publishers"] == -1
        assert planner["grid.inflation_radius"] == expected_radius
        assert adapter["global_route.body_clearance_radius"] == expected_radius
        assert adapter["dynamic_obstacles.clearance_radius"] == expected_radius
        assert bool(planner.get("competition.enabled", False)) == (profile == "competition")
        if profile == "competition":
            assert planner["competition.recovery_enabled"] is True
            assert planner["competition.recovery_max_distance"] == .40
            assert planner["competition.recovery_speed"] == .06
            assert planner["competition.recovery_timeout"] == 8.0
        else:
            assert planner.get("competition.recovery_enabled", False) is False
        assert planner["grid.resolution"] == .10
        assert planner["grid.precise_inflation"] is True
        assert planner["raw.turning_half_width"] == .28
        assert planner["control.goal_tolerance"] < adapter["global_route.final_reached_tolerance"]
        assert adapter["layer_tracking.search_below_min"] == .10
        assert adapter["layer_tracking.search_below_max"] == .90
        assert planner["raw.forward_max_x"] == (.60 if profile == "competition" else .70)
        assert planner["raw.forward_half_width"] == (.24 if profile == "competition" else .30)
        assert adapter["global_route.preferred_clearance_radius"] == (
            .40 if profile == "competition" else .50)
        print("PASS:", profile, "effective launch defaults; motion disabled, clearance", expected_radius)


if __name__ == "__main__":
    main()
