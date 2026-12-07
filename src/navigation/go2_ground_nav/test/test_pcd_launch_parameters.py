#!/usr/bin/env python3
"""Inspect effective Foxy launch parameters without executing any ROS node."""
import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

launch_file = Path(get_package_share_directory("vehicle_simulator")) / "launch/system_real_robot_pcd_ground_grid_navigation.launch.py"
spec = importlib.util.spec_from_file_location("tested_pcd_launch", launch_file)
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
        for entry in evaluate_parameters(context, action._Node__parameters):
            if isinstance(entry, dict):
                parameters.append(entry)
planner = next(p for p in parameters if "global_route.path_topic" in p)
adapter = next(p for p in parameters if "global_route.body_clearance_radius" in p)
gate = next(p for p in parameters if "expected_existing_sport_publishers" in p)
assert planner["control.max_speed"] == .10
assert planner["control.max_yaw_rate"] == .20
assert planner["grid.resolution"] == .10
assert planner["grid.inflation_radius"] == adapter["global_route.body_clearance_radius"] == .35
assert planner["control.goal_tolerance"] < adapter["global_route.final_reached_tolerance"]
assert adapter["global_route.planar_tracking"] is True
assert adapter["layer_tracking.search_below_min"] == .10
assert adapter["layer_tracking.search_below_max"] == .90
assert adapter["layer_tracking.search_below_min"] < .514 < adapter["layer_tracking.search_below_max"]
assert planner["grid.slope_filter_radius"] == 1
assert planner["global_route.path_topic"] == "/far_pcd_terrain_adapter/global_guide_path"
assert gate["enable_motion"] is False
assert gate["expected_existing_sport_publishers"] == -1
print("PASS: effective PCD launch parameters; consistent clearances/tolerances, motion disabled")
