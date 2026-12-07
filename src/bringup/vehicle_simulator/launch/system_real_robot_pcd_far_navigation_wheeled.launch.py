"""Measured differential-drive base, sole FAR route, checked USB transport."""
import importlib.util
import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _module(name, filename):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).resolve().with_name(filename))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def build_wheeled_actions(context):
    profile_module = _module("validated_wheeled_profile", "wheeled_navigation_profile.py")
    enabled = profile_module.parse_bool(LaunchConfiguration("enable_motion").perform(context), "enable_motion")
    dry_run = profile_module.parse_bool(LaunchConfiguration("bridge_dry_run").perform(context), "bridge_dry_run")
    profile = profile_module.load_wheeled_profile(
        LaunchConfiguration("wheeled_config").perform(context), enabled, dry_run)
    bridge = Path(LaunchConfiguration("bridge_path").perform(context)).expanduser()
    if not bridge.is_absolute() or not bridge.is_file() or not os.access(str(bridge), os.R_OK):
        raise ValueError("External wheel bridge is not a readable absolute file: " + str(bridge))
    # Physical geometry has a single source. Reject launch arguments that could
    # otherwise make localization, FAR and collision sweeps disagree.
    configured_arguments = {
        "sensorOffsetX": "sensor_offset_x", "sensorOffsetY": "sensor_offset_y",
        "robotGroundOffset": "robot_ground_offset", "mid360Roll": "mid360_roll",
        "mid360Pitch": "mid360_pitch", "mid360Yaw": "mid360_yaw",
        "mid360X": "mid360_x", "mid360Y": "mid360_y", "mid360Z": "mid360_z",
        "maxSpeed": "max_speed", "maxYawRate": "max_yaw_rate",
    }
    for argument, key in configured_arguments.items():
        if argument in context.launch_configurations:
            value = float(context.launch_configurations[argument])
            if not math.isfinite(value) or not math.isclose(value, profile[key], abs_tol=1e-12):
                raise ValueError("Set " + key + " in wheeled_config; conflicting launch argument: " + argument)
    base = _module("wheeled_unified_navigation_base", "system_real_robot_pcd_ground_grid_navigation.launch.py")
    planner = LaunchConfiguration("local_planner").perform(context)
    if planner not in ("grid", "cmu", "hybrid"):
        raise ValueError("local_planner must be grid, cmu or hybrid")
    static_map_only = profile_module.parse_bool(
        LaunchConfiguration("static_map_only").perform(context), "static_map_only")
    if static_map_only and planner != "hybrid":
        raise ValueError("static_map_only requires local_planner:=hybrid")
    algorithm = LaunchConfiguration("planning_algorithm").perform(context)
    if algorithm not in ("hybrid", "astar2d"):
        raise ValueError("planning_algorithm must be hybrid or astar2d")
    if algorithm == "astar2d" and (planner != "hybrid" or not profile["can_spin_in_place"]):
        raise ValueError("astar2d requires the Hybrid control chain and a base that can spin in place")
    return list(base.generate_launch_description(profile_name="standard", far_mode=True,
        cmu_local_planner=planner == "cmu", hybrid_mode=planner == "hybrid",
        static_map_only=static_map_only,
        planning_algorithm=algorithm,
        optimized_mode=True, local_priority_mode=True, unified_route_mode=True,
        wheeled_profile=profile).entities)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("wheeled_config", default_value=os.environ.get("WHEELED_CONFIG",
            str(Path(get_package_share_directory("wheeled_nav")) / "config" / "wheeled_base.yaml"))),
        DeclareLaunchArgument("bridge_path", default_value=os.environ.get(
            "WHEELED_BRIDGE_PATH", "/home/cvir/ros2_bridge/rostoc.py")),
        DeclareLaunchArgument("enable_motion", default_value="false"),
        DeclareLaunchArgument("bridge_dry_run", default_value="true"),
        # grid: go2_grid_planner executes FAR's route (option A, default).
        # cmu: CMU localPlanner + pathFollower follow FAR /way_point (option B).
        DeclareLaunchArgument("local_planner", default_value="grid"),
        DeclareLaunchArgument("static_map_only", default_value="false"),
        DeclareLaunchArgument("planning_algorithm", default_value="hybrid"),
        OpaqueFunction(function=build_wheeled_actions),
    ])
