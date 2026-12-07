"""Prebuilt-PCD localization/global route with the ground-grid controller.

The normal entry keeps its original adapter route. The explicit FAR wrapper
replaces only route search and goal bridging with the simulation's FAR chain.
Both use real sensor/localization sources; motion requires the shell guard.
"""

import importlib.util
import ipaddress
import json
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


_far_profile_spec = importlib.util.spec_from_file_location(
    "pcd_far_navigation_profile", Path(__file__).resolve().with_name("pcd_far_navigation_profile.py"))
if _far_profile_spec is None or _far_profile_spec.loader is None:
    raise RuntimeError("Cannot load shared FAR navigation profile")
_far_profile = importlib.util.module_from_spec(_far_profile_spec)
_far_profile_spec.loader.exec_module(_far_profile)


def _flatten_parameters(values, prefix=""):
    """Avoid duplicate nested/dotted keys in Foxy's generated parameter YAML."""
    flattened = {}
    for key, value in values.items():
        name = prefix + key
        if isinstance(value, dict):
            flattened.update(_flatten_parameters(value, name + "."))
        else:
            flattened[name] = value
    return flattened


def _validate_wheeled_livox_config(filename):
    """Validate one wheel lidar and one host without touching network devices."""
    path = Path(filename).expanduser()
    if not path.is_absolute() or not path.is_file():
        raise ValueError("wheeled_livox_config must be a readable absolute JSON file: " + str(path))

    def numeric_ipv4(value):
        if not isinstance(value, str):
            raise ValueError("Wheel MID360 IP values must be numeric IPv4 strings")
        return str(ipaddress.IPv4Address(value))

    try:
        with path.open(encoding="utf-8") as source:
            config = json.load(source)
        lidars = config["lidar_configs"]
        supported_models = ("MID360", "Mid360s")
        device_sections = [key for key in supported_models if key in config]
        if len(device_sections) != 1:
            raise ValueError("Wheel lidar JSON requires exactly one device section; "
                             "supported model keys: MID360, Mid360s (case-sensitive)")
        device = config[device_sections[0]]
        host = device["host_net_info"]
        if not isinstance(lidars, list) or len(lidars) != 1:
            raise ValueError("wheeled_livox_config must describe exactly one MID360")
        lidar_ip = numeric_ipv4(lidars[0]["ip"])
        host_ips = {numeric_ipv4(host[key]) for key in
                    ("cmd_data_ip", "push_msg_ip", "point_data_ip", "imu_data_ip")}
        if len(host_ips) != 1:
            raise ValueError("Wheel MID360 command, push, point and IMU destinations must use one host IP")
        host_ip = next(iter(host_ips))
        if lidar_ip == host_ip:
            raise ValueError("Wheel lidar and host IP must differ")
        if host.get("log_data_ip", "") not in ("", host_ip):
            raise ValueError("Wheel MID360 log destination must be empty or the same host IP")
        for endpoints in (host, device["lidar_net_info"]):
            for name, value in endpoints.items():
                if name.endswith("_port") and (isinstance(value, bool) or
                        not isinstance(value, int) or not 1 <= value <= 65535):
                    raise ValueError("Invalid wheel MID360 UDP port: " + name)
    except (KeyError, TypeError, OSError, json.JSONDecodeError) as error:
        raise ValueError("Invalid wheeled_livox_config: " + str(error)) from error
    return path, lidar_ip, host_ip


def generate_launch_description(profile_name="standard", far_mode=False, optimized_mode=False,
                                local_priority_mode=False, unified_route_mode=False,
                                wheeled_profile=None, cmu_local_planner=False, hybrid_mode=False,
                                static_map_only=False, planning_algorithm="hybrid"):
    if planning_algorithm not in ("hybrid", "astar2d") or (planning_algorithm == "astar2d" and not hybrid_mode):
        raise ValueError("astar2d requires the wheeled Hybrid control chain")
    if static_map_only and not hybrid_mode:
        raise ValueError("Static-map-only navigation requires the Hybrid entry")
    if hybrid_mode and (wheeled_profile is None or cmu_local_planner):
        raise ValueError("Hybrid entry requires the wheeled base without the CMU follower")
    if cmu_local_planner and wheeled_profile is None:
        raise ValueError("The CMU local planner entry is only wired for the wheeled base")
    if profile_name not in ("standard", "competition"):
        raise ValueError("Unsupported PCD navigation profile: " + str(profile_name))
    if unified_route_mode and not (far_mode and optimized_mode and local_priority_mode):
        raise ValueError("Unified routes require FAR, optimized input and observed-obstacle fusion")
    wheel_module = None
    if wheeled_profile is not None:
        if not unified_route_mode or profile_name != "standard":
            raise ValueError("Wheeled deployment requires the standard unified FAR profile")
        spec = importlib.util.spec_from_file_location("wheeled_navigation_profile",
            Path(__file__).resolve().with_name("wheeled_navigation_profile.py"))
        wheel_module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(wheel_module)
    pcd_path = LaunchConfiguration("pcd_path")
    enable_motion = LaunchConfiguration("enable_motion")
    start_rviz = LaunchConfiguration("start_rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    sensor_offset_x = LaunchConfiguration("sensorOffsetX")
    sensor_offset_y = LaunchConfiguration("sensorOffsetY")
    max_speed = LaunchConfiguration("maxSpeed")
    max_yaw_rate = LaunchConfiguration("maxYawRate")
    planner_executable = "go2_grid_planner_local_priority" if local_priority_mode else "go2_grid_planner"
    if unified_route_mode:
        planner_executable = "go2_grid_planner_unified"

    adapter_config = os.path.join(
        get_package_share_directory("far_pcd_terrain_adapter"),
        "config", "far_pcd_terrain_adapter.yaml",
    )
    with open(adapter_config, "r", encoding="utf-8") as source:
        adapter_params = _flatten_parameters(
            yaml.safe_load(source)["far_pcd_terrain_adapter"]["ros__parameters"]
        )
    with open(os.path.join(
        get_package_share_directory("go2_ground_nav"), "config", "pcd_navigation_overrides.yaml"
    ), "r", encoding="utf-8") as source:
        pcd_profile = yaml.safe_load(source)
    if profile_name == "competition":
        # Competition is a separate, explicit entry. Keep the normal profile
        # unchanged, including its conservative circle and raw-cloud checks.
        with open(os.path.join(
            get_package_share_directory("go2_ground_nav"),
            "config", "pcd_competition_overrides.yaml"
        ), "r", encoding="utf-8") as source:
            competition_profile = yaml.safe_load(source)
        for component in ("adapter", "planner"):
            pcd_profile[component].update(competition_profile[component])
    adapter_params.update(pcd_profile["adapter"])
    adapter_params.update({
        "map.pcd_path": pcd_path,
        "map.publish_full_map": False,  # NDT already publishes the RViz map.
        "layer_tracking.sensor_offset_x": sensor_offset_x,
        "layer_tracking.sensor_offset_y": sensor_offset_y,
        "layer_tracking.robot_ground_offset": ParameterValue(
            LaunchConfiguration("robotGroundOffset"), value_type=float
        ),
        # Keep the supported-surface search window in the shared PCD profile.
        # 0.50 m is the nominal offset, NOT a physical maximum: the real scan
        # has a supported floor about 0.514 m below the odometry reference.
        "global_route.publish_guide_waypoint": False,
    })
    if far_mode:
        _far_profile.apply_far_adapter_profile(adapter_params)
    if wheel_module is not None:
        wheel_module.apply_wheeled_navigation_profile(wheeled_profile, adapter=adapter_params)
    if hybrid_mode:
        adapter_params["layer_tracking.stable_global_terrain"] = True

    driver_launch = PathJoinSubstitution([
        FindPackageShare("livox_ros_driver2"), "launch_ROS2", "pointcloud_MID360_launch.py",
    ])
    terrain_launch = PathJoinSubstitution([
        FindPackageShare("terrain_analysis"), "launch", "terrain_analysis.launch",
    ])
    point_lio_config = os.environ.get("WHEELED_LIO_CONFIG") or PathJoinSubstitution([
        FindPackageShare("point_lio_unilidar"), "config", "mid360.yaml",
    ])
    ndt_config = os.path.join(
        get_package_share_directory("ndt_initial_localizer"),
        "config", "ndt_initial_localizer.yaml",
    )
    with open(ndt_config, "r", encoding="utf-8") as source:
        ndt_params = dict(yaml.safe_load(source)["/**"]["ros__parameters"])
    # Modify the nested YAML value itself. Adding a dotted top-level key here
    # would serialize two copies of the same ROS parameter in Foxy.
    # RViz 2D Pose Estimate supplies z≈0, while this PCD contains valid
    # walls/ceiling up to z≈5 m; the default 5 m-tall ROI discards most of it.
    ndt_params["initial_guess"] = dict(ndt_params["initial_guess"])
    ndt_params["initial_guess"]["roi_size_z"] = 10.0
    if far_mode:
        ndt_params["odometry_guard"] = dict(ndt_params["odometry_guard"])
        ndt_params["odometry_guard"]["max_translation_step"] = 1.0
    ndt_params.update({
        "map.pcd_path": pcd_path,
        "map.full_publish_interval_sec": 0.0,
        "planner_map.enabled": False,
        "registration.enable_gicp_refinement": ParameterValue(
            LaunchConfiguration("enable_gicp_refinement"), value_type=bool
        ),
        "gicp.enabled": ParameterValue(
            LaunchConfiguration("enable_gicp_refinement"), value_type=bool
        ),
        "periodic_check.enabled": ParameterValue(
            LaunchConfiguration("enable_periodic_check"), value_type=bool
        ),
        # Tall scans can make a whole-scene 5% height quantile land on a wall.
        # Use nearby source points before checking the sensor-to-floor gap.
        "matching_filter.ground_z.source_near_robot_radius": 2.5,
        "matching_filter.ground_z.source_near_robot_min_points": 300,
        "matching_filter.ground_z.min_sensor_to_ground_gap": 0.25,
        "matching_filter.ground_z.max_sensor_to_ground_gap": 0.90,
    })
    if wheel_module is not None:
        height = wheeled_profile["robot_ground_offset"]
        tolerance = wheeled_profile["ground_height_tolerance"]
        ndt_params.update({
            "matching_filter.ground_z.min_sensor_to_ground_gap": height - tolerance,
            "matching_filter.ground_z.max_sensor_to_ground_gap": height + tolerance,
        })
        # A low residual can still place the base outside the mapped floor.
        # Modify nested defaults directly to avoid duplicate Foxy parameters.
        ndt_params["validation"] = dict(ndt_params["validation"])
        ndt_params["validation"]["require_robot_ground_support"] = True
        ndt_params["validation"]["require_unambiguous_result"] = True
        support = dict(ndt_params["validation"].get("robot_ground_support", {}))
        support.update({
            "sensor_offset_x": wheeled_profile["sensor_offset_x"],
            "sensor_offset_y": wheeled_profile["sensor_offset_y"],
            "radius": 0.4, "min_points": 3,
            "min_sensor_to_ground_gap": height - tolerance,
            "max_sensor_to_ground_gap": height + tolerance,
        })
        ndt_params["validation"]["robot_ground_support"] = support
    ground_config = os.path.join(
        get_package_share_directory("go2_ground_nav"), "config", "outdoor_ground_nav.yaml",
    )
    with open(ground_config, "r", encoding="utf-8") as source:
        ground_defaults = yaml.safe_load(source)
    # Foxy gives node-specific YAML parameters precedence over later wildcard
    # override files. Merge each node's defaults first, then pass one mapping.
    ground_params = dict(ground_defaults["go2_grid_planner"]["ros__parameters"])
    # Keep global clearance, local clearance and completion thresholds in one
    # profile, also consumed by the isolated closed-loop regression.
    ground_params.update(pcd_profile["planner"])
    if optimized_mode:
        ground_params["raw.reliable_qos"] = True
        ground_params["raw.max_source_age"] = 0.5
    if local_priority_mode:
        with open(os.environ.get("WHEELED_LIO_CONFIG") or os.path.join(get_package_share_directory("point_lio_unilidar"),
                               "config", "mid360.yaml"), encoding="utf-8") as source:
            mapping = yaml.safe_load(source)["/**"]["ros__parameters"]["mapping"]
        if mapping.get("extrinsic_est_en", False):
            raise ValueError("Local obstacle fusion requires fixed Point-LIO extrinsics")
        ground_params.update({
            "local_priority.enabled": True,
            "local_priority.lidar_translation": mapping["extrinsic_T"],
            "local_priority.lidar_rotation": mapping["extrinsic_R"],
        })
    ground_params.update({
        "robot.sensor_offset_x": ParameterValue(sensor_offset_x, value_type=float),
        "robot.sensor_offset_y": ParameterValue(sensor_offset_y, value_type=float),
        "control.max_speed": ParameterValue(max_speed, value_type=float),
        "control.max_yaw_rate": ParameterValue(max_yaw_rate, value_type=float),
    })
    if wheel_module is not None:
        wheel_module.apply_wheeled_navigation_profile(wheeled_profile, planner=ground_params)
        # Consume the newest cloud frames after a costly terrain rebuild rather
        # than draining five old frames. Odometry history and age checks stay intact.
        ground_params["input.sensor_queue_depth"] = 1
        ground_params["diagnostics.callback_log_interval_sec"] = 2.0
    gate_params = dict(ground_defaults["go2_sport_command_gate"]["ros__parameters"])
    gate_params.update({
        "enable_motion": ParameterValue(enable_motion, value_type=bool),
        "expected_existing_sport_publishers": ParameterValue(
            LaunchConfiguration("expectedSportPublishers"), value_type=int
        ),
        "max_speed": ParameterValue(max_speed, value_type=float),
        "max_yaw_rate": ParameterValue(max_yaw_rate, value_type=float),
        # Match the upstream pathFollower's 100 Hz loop with pubSkipNum=1.
        # Keep the legacy entries at their existing 10 Hz output cadence.
        "publish_rate_hz": 50.0 if far_mode else 10.0,
    })
    rviz_config = PathJoinSubstitution([
        FindPackageShare("vehicle_simulator"), "rviz",
        ("pcd_hybrid_navigation_real.rviz" if hybrid_mode else
         "pcd_far_navigation_real_optimized.rviz" if optimized_mode else
         "pcd_far_navigation_real.rviz" if far_mode else "pcd_ground_grid_operator.rviz"),
    ])

    def launch_far_route(context):
        # Resolve the selected speed before calculating the shared forward
        # clearance. Construction only: this function never starts a process.
        _far_profile.apply_far_planner_profile(
            ground_params, profile_name, max_speed.perform(context),
            ParameterValue(LaunchConfiguration("reverseDistanceLimit"), value_type=float))
        with open(os.path.join(
            get_package_share_directory("far_planner"), "config", "pcd_interactive_sim.yaml"
        ), "r", encoding="utf-8") as source:
            far_params = _flatten_parameters(yaml.safe_load(source)["far_planner"]["ros__parameters"])
        _far_profile.apply_far_native_profile(
            far_params, ParameterValue(sensor_offset_x, value_type=float),
            ParameterValue(LaunchConfiguration("robotGroundOffset"), value_type=float),
            ground_params["grid.inflation_radius"])
        bridge_params = {
                "robot_ground_offset": ParameterValue(
                    LaunchConfiguration("robotGroundOffset"), value_type=float),
                "sensor_offset_x": ParameterValue(sensor_offset_x, value_type=float),
                "sensor_offset_y": ParameterValue(sensor_offset_y, value_type=float),
                "planning_radius": float(ground_params["grid.inflation_radius"]),
                "ready_topic": "/localization_ready",
                "odom_topic": "/state_estimation",
                "scan_topic": "/registered_scan",
                "terrain_topic": "/terrain_map",
                "terrain_snapshot_topic": "/far_real/terrain_snapshot",
                "goal_input_topic": "/go2_ground_nav/clicked_goal",
                "goal_output_topic": "/goal_point",
            }
        if unified_route_mode:
            spec = importlib.util.spec_from_file_location("unified_route_profile",
                Path(__file__).resolve().with_name("unified_route_profile.py"))
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            module.apply_unified_route_profile(ground_params, bridge_params, far_params)
        if wheel_module is not None:
            wheel_module.apply_wheeled_navigation_profile(wheeled_profile,
                planner=ground_params, bridge=bridge_params, far=far_params)
            bridge_params["input.reconnect_stale_after_sec"] = 2.0
            bridge_params["visualization.external_process"] = True
            # Tolerate brief sensor/DDS jitter on the loaded NX instead of revoking
            # the FAR route on every late frame (observed stop-and-go). Obstacle
            # hold covers the longer sync limit; the planner still rechecks the
            # route against local obstacles every control tick.
            far_params["terrain_snapshot_max_age"] = 1.0
            far_params["terrain_snapshot_tolerate_unhealthy"] = True
            ground_params["unified_route.input_max_age"] = 0.8
            ground_params["unified_route.hold_on_empty_route"] = True
            ground_params["raw.obstacle_hold_seconds"] = 0.7
            bridge_params["input.max_age"] = 0.8
            bridge_params["shared_obstacles_max_age"] = 0.8
            # Upstream FAR default (3): keep the current homotopy for a few cycles
            # instead of flipping between near-equal routes every replan.
            far_params["g_planner/path_momentum_thred"] = 3
            # Keep the followed route while clearance stays >= clearance-0.04 m (0.26 m,
            # above the 0.25 m half body width); new routes still need full clearance.
            far_params["native_path_retain_margin"] = 0.04
            # The controller must accept exactly what FAR retains, or it refuses a
            # route FAR keeps publishing and the robot deadlocks (15:28 run).
            ground_params["unified_route.route_clearance"] = (
                float(ground_params["grid.inflation_radius"]) - far_params["native_path_retain_margin"])
            # Live terrain heights flicker 0.10-0.14 m on surveyed flat floor and
            # toggled FAR between straight and detour routes (15:48 run). On static
            # floor cells a live point must reach 0.20 m; raw obstacles unaffected.
            ground_params["grid.live_mapped_floor_min_obstacle_height"] = 0.20
            bridge_params["live.floor_max_height"] = float(wheeled_profile["obstacle_height"])
            bridge_params["live.mapped_floor_min_obstacle_height"] = 0.20
            # Competition mode A (2026-10-22): fewer serial stop gates.
            # FAR leg from the robot uses the controller clearance; both sides may
            # leave a wall they are already closer to than that, never closer.
            far_params["native_path_first_leg_clearance"] = ground_params["unified_route.route_clearance"]
            far_params["native_path_escape"] = True
            # Prefer less initial turning among collision-checked repair routes.
            far_params["native_path_initial_turn_cost"] = 0.5
            far_params["native_path_initial_turn_cost_cap"] = 1.0
            ground_params["unified_route.escape_enabled"] = True
            # Stops on "turned without progress" are disabled; collision checks remain.
            ground_params["unified_route.turn_watchdogs"] = False
            # Keep the last checked route through brief FAR gaps (rechecked every tick).
            ground_params["global_route.max_age"] = 3.0
            # Measured 2026-10-22 at 0.30 rad/s on this base: left turned 2.85x and
            # right 2.39x the command (1330 deg swept in 70 s). The controller plans
            # actual rates and divides only the published command by these ratios.
            ground_params["control.measured_yaw_ratio_left"] = 2.8
            ground_params["control.measured_yaw_ratio_right"] = 2.4
            # Route commitment: keep executing the checked route for up to 8 s when
            # FAR flips to a detour on the other side (target jumped >0.6 m every
            # 3-10 s and aborted each turn half way, 17:20 run). Blocked = switch now.
            ground_params["unified_route.commit_seconds"] = 8.0
            ground_params["unified_route.commit_switch_distance"] = 0.6
        if hybrid_mode:
            # Keep the mature raw obstacle producer, but it owns no motion output
            # and consumes no Hybrid route. Smac and its continuous follower are
            # the only active route/control chain for this explicit entry.
            ground_params["global_route.path_topic"] = "/hybrid_astar/unused_shadow_route"
            p = wheeled_profile
            hybrid_config = os.path.join(get_package_share_directory("wheeled_hybrid_nav"),
                                         "config", "hybrid.yaml")
            common = {"sensor_offset_x": float(p["sensor_offset_x"]),
                      "sensor_offset_y": float(p["sensor_offset_y"])}
            with open(hybrid_config, encoding="utf-8") as source:
                hybrid_params = dict(yaml.safe_load(source)["hybrid_planner"]["ros__parameters"])
            # Foxy node-specific YAML otherwise overrides the actual wheel calibration.
            hybrid_params.update({**common,
                "static_map_only": static_map_only,
                "planning_algorithm": planning_algorithm,
                "planning_radius": float(p["planning_radius"]),
                "allow_spin_in_place": bool(p["can_spin_in_place"]),
                "allow_reverse": planning_algorithm == "hybrid",
                "free_height": float(p["free_height"]),
                "obstacle_height": float(p["obstacle_height"]),
                "obstacle_max_height": float(p["obstacle_max_height"]),
                "visibility.lidar_translation": mapping["extrinsic_T"],
                "visibility.lidar_rotation": mapping["extrinsic_R"],
                "visibility.adapter_translation": [
                    float(LaunchConfiguration(name).perform(context))
                    for name in ("mid360X", "mid360Y", "mid360Z")],
            })
            route_nodes = [
                Node(package="wheeled_nav", executable="wheeled_terrain_hazards",
                     name="wheeled_terrain_hazards", output="screen", parameters=[{
                         **common, "sensor_height": float(p["robot_ground_offset"]),
                         "free_height": float(p["free_height"])}]),
                Node(package="wheeled_hybrid_nav", executable="hybrid_planner",
                     name="hybrid_planner", output="screen", parameters=[hybrid_params],
                     remappings=[("/far_pcd_terrain_adapter/terrain_cloud", "/wheeled_nav/planning_terrain")]),
                Node(package="wheeled_hybrid_nav", executable="hybrid_follower.py",
                     name="hybrid_follower", output="screen", prefix=["/usr/bin/python3"],
                     remappings=[("/wheeled_nav/cmd_vel_raw", os.environ.get(
                         "INTEGRATION_NAV_TOPIC", "/wheeled_nav/cmd_vel_raw"))],
                     parameters=[hybrid_config, common, {
                         "max_speed": float(p["max_speed"]),
                         "max_yaw_rate": float(p["max_yaw_rate"]),
                         "max_acceleration": float(p["max_linear_acceleration"]),
                         "max_yaw_acceleration": float(p["max_yaw_acceleration"]),
                         # The 22:02 physical run measured left/right response
                         # 2.879/2.380 with ~0.20 s delay. The small-rate estimate
                         # from the earlier run did not describe normal turns.
                         "lookahead": 0.25,
                         # Keep the tested collision fallback for short curves;
                         # an 18 cm minimum blocked the captured escape route.
                         "minimum_lookahead": 0.06,
                         # The physical one-second test moved at 0.10 rad/s;
                         # lower spin commands stalled with a residual angle.
                         "min_spin_command_yaw_rate": 0.15 if planning_algorithm == "astar2d" else 0.10,
                         # Raise stationary output without raising moving or USB limits.
                         "max_spin_yaw_rate": 0.45 if planning_algorithm == "astar2d" else 0.0,
                         "min_spin_hold_time": 0.20,
                         "measured_yaw_ratio_left": 2.8,
                         "measured_yaw_ratio_right": 2.4}]),
            ]
            return [
                *[RegisterEventHandler(OnProcessExit(target_action=node,
                    on_exit=[EmitEvent(event=Shutdown(reason="Hybrid planner/follower exited"))]))
                    for node in route_nodes],
                *route_nodes,
                *([] if static_map_only else [Node(package="go2_ground_nav", executable=planner_executable,
                     name="go2_grid_planner", output="screen", parameters=[ground_params],
                     remappings=[("/go2_ground_nav/cmd_vel_raw", "/wheeled_nav/cmd_vel_grid_shadow"),
                                 ("/go2_ground_nav/cmd_vel_gated", "/wheeled_nav/cmd_vel")])]),
                Node(package="go2_ground_nav", executable="pcd_far_real_visualizer.py",
                     name="pcd_far_real_visualizer", output="screen", prefix=["/usr/bin/python3"],
                     parameters=[{key: bridge_params[key] for key in (
                         "robot_ground_offset", "sensor_offset_x", "sensor_offset_y",
                         "planning_radius", "odom_topic")}]),
            ]
        cmu_nodes = []
        if wheel_module is not None and cmu_local_planner:
            # Option B (upstream FAR demo architecture): FAR /way_point ->
            # CMU localPlanner (path library, live terrain) -> pathFollower ->
            # the unchanged wheeled command gate. go2_grid_planner keeps running
            # only as the shared-obstacle producer FAR's snapshot requires; its
            # command goes to an unused topic so the gate still sees ONE source.
            p = wheeled_profile
            cmu_nodes = [
                Node(package="local_planner", executable="localPlanner", name="localPlanner",
                     output="screen", parameters=[{
                    "pathFolder": os.path.join(get_package_share_directory("local_planner"), "paths"),
                    "vehicleLength": float(p["base_length"]), "vehicleWidth": float(p["base_width"]),
                    "sensorOffsetX": float(p["sensor_offset_x"]), "sensorOffsetY": float(p["sensor_offset_y"]),
                    "twoWayDrive": False, "laserVoxelSize": 0.05, "terrainVoxelSize": 0.1,
                    "useTerrainAnalysis": True, "checkObstacle": True, "checkRotObstacle": False,
                    # /utlidar/transformed_cloud is already body self-filtered by the adapter.
                    "useRawScanSafetyLayer": True, "rawSafetyCloudTopic": "/utlidar/transformed_cloud",
                    "rawSafetyMinRange": float(p["raw_min_range"]),
                    "rawSafetyMinRelZ": float(p["raw_min_rel_z"]), "rawSafetyMaxRelZ": float(p["raw_max_rel_z"]),
                    "rawSafetyTimeout": 0.5, "rawSafetyObstacleHeight": 1.5,
                    "rawSafetyOutlierRadius": 0.12, "rawSafetyMinNeighbors": 2,
                    "adjacentRange": 3.0,
                    # Live floor flickers 0.10-0.14 m on this base (2026-10-22).
                    "obstacleHeightThre": 0.16, "groundHeightThre": 0.08,
                    "costHeightThre": 0.08, "costScore": 0.02, "useCost": False, "pointPerPathThre": 1,
                    "minRelZ": float(p["terrain_min_rel_z"]), "maxRelZ": float(p["raw_max_rel_z"]),
                    "maxSpeed": float(p["max_speed"]), "dirWeight": 0.02, "dirThre": 90.0,
                    "dirToVehicle": False, "pathHysteresisScoreRatio": 0.55,
                    "pathHysteresisGoalErrorAllowance": 30.0, "useActivePathDirection": False,
                    "pathScale": 1.0, "minPathScale": 0.75, "pathScaleStep": 0.25,
                    "pathScaleBySpeed": True, "minPathRange": 1.0, "pathRangeStep": 0.5,
                    "pathRangeBySpeed": True, "pathCropByGoal": True,
                    "autonomyMode": True, "autonomySpeed": float(p["max_speed"]),
                    "joyToSpeedDelay": 2.0, "joyToCheckObstacleDelay": 5.0, "goalClearRange": 0.5,
                }]),
                Node(package="local_planner", executable="pathFollower", name="pathFollower",
                     output="screen", parameters=[{
                    "sensorOffsetX": float(p["sensor_offset_x"]), "sensorOffsetY": float(p["sensor_offset_y"]),
                    "pubSkipNum": 4, "twoWayDrive": False, "lookAheadDis": 0.5,
                    "yawRateGain": 1.5, "stopYawRateGain": 1.5,
                    "maxYawRate": 0.97 * float(p["max_yaw_rate"]) * 180.0 / 3.141592653589793,
                    "maxYawAccel": 40.0, "yawRateDeadband": 3.0,
                    "maxSpeed": float(p["max_speed"]), "maxAccel": float(p["max_linear_acceleration"]),
                    "switchTimeThre": 1.0, "dirDiffThre": 0.4, "omniDirDiffThre": 1.5, "noRotSpeed": 10.0,
                    "stopDisThre": 0.3, "slowDwnDisThre": 0.75, "useInclRateToSlow": False,
                    "useInclToStop": False, "stopTime": 5.0, "noRotAtStop": False, "noRotAtGoal": True,
                    "autonomyMode": True, "autonomySpeed": float(p["max_speed"]),
                    "joyToSpeedDelay": 2.0, "goalCloseDis": 0.4, "pathTimeout": 1.0,
                    "is_real_robot": False, "differentialDrive": True, "stampWithNow": True,
                    "measuredYawRatioLeft": ground_params["control.measured_yaw_ratio_left"],
                    "measuredYawRatioRight": ground_params["control.measured_yaw_ratio_right"],
                }], remappings=[("/cmd_vel", "/wheeled_nav/cmd_vel_raw")]),
            ]
        bridge = Node(
            package="go2_ground_nav", executable=("pcd_far_unified_bridge.py"
                if unified_route_mode else "pcd_far_real_bridge.py"),
            name="pcd_far_real_bridge", output="screen", parameters=[bridge_params],
            # CMake preserves this script's env-python shebang. Interactive NX
            # terminals activate Conda, whose Python cannot load Foxy modules.
            **({"prefix": ["/usr/bin/python3"]} if wheel_module is not None else {}))
        far_planner = Node(
            package="far_planner", executable=("far_planner_unified"
                if unified_route_mode else "far_planner"), name="far_planner",
            output="screen", parameters=[far_params], remappings=[
                ("/odom_world", "/state_estimation"),
                ("/terrain_cloud", "/far_real/terrain_snapshot"),
                ("/terrain_local_cloud", "/terrain_map"),
                ("/scan_cloud", "/registered_scan"),
            ])
        route_nodes = [bridge, far_planner]
        visualization_nodes = []
        if wheel_module is not None:
            # Rendering large grid markers and trajectory histories must not
            # block the safety-critical complete terrain snapshot publisher.
            visualization_nodes.append(Node(
                package="go2_ground_nav", executable="pcd_far_real_visualizer.py",
                name="pcd_far_real_visualizer", output="screen", prefix=["/usr/bin/python3"],
                parameters=[{key: bridge_params[key] for key in (
                    "robot_ground_offset", "sensor_offset_x", "sensor_offset_y",
                    "planning_radius", "odom_topic")}]))
        return [
            # A lost route producer must shut down its command stack, even if
            # the last route was still fresh when the process disappeared.
            *[RegisterEventHandler(OnProcessExit(
                target_action=node,
                on_exit=[EmitEvent(event=Shutdown(reason="Real FAR route planner/bridge process exited"))]))
                for node in route_nodes],
            *route_nodes,
            *visualization_nodes,
            Node(package="go2_ground_nav", executable=planner_executable,
                 name="go2_grid_planner", output="screen", parameters=[ground_params],
                 remappings=([("/go2_ground_nav/cmd_vel_raw",
                               "/wheeled_nav/cmd_vel_grid_shadow" if cmu_local_planner
                               else "/wheeled_nav/cmd_vel_raw"),
                              ("/go2_ground_nav/cmd_vel_gated", "/wheeled_nav/cmd_vel")]
                             if wheel_module is not None else [])),
            *cmu_nodes,
        ]

    navigation_actions = ([OpaqueFunction(function=launch_far_route)] if far_mode else [
        Node(package="go2_ground_nav", executable="go2_map_goal_bridge",
             name="go2_map_goal_bridge", output="screen"),
        Node(package="go2_ground_nav", executable=planner_executable,
             name="go2_grid_planner", output="screen", parameters=[ground_params]),
    ])

    if wheel_module is not None:
        command_gate = Node(package="wheeled_nav", executable="wheeled_command_gate",
            name="wheeled_command_gate", output="screen", parameters=[{
                "enable_motion": ParameterValue(enable_motion, value_type=bool),
                "bridge_dry_run": ParameterValue(LaunchConfiguration("bridge_dry_run"), value_type=bool),
                "max_speed": wheeled_profile["max_speed"],
                "max_yaw_rate": wheeled_profile["max_yaw_rate"],
                "expected_final_subscribers": 1 if static_map_only else 2,
            }])
        chassis_bridge_command = ["/usr/bin/python3", LaunchConfiguration("bridge_path"),
            "--ros-args", "-r", "__node:=wheeled_chassis_bridge",
            "-p", "port:="+os.environ.get("WHEELED_USB_PORT","auto"),
            "-p", "baud_rate:="+os.environ.get("WHEELED_USB_BAUD","115200"),
            "-p", "cmd_vel_topic:=/wheeled_nav/cmd_vel",
            "-p", ["dry_run:=", LaunchConfiguration("bridge_dry_run")]]
        for name, value in wheeled_profile.get("bridge_parameters", {}).items():
            chassis_bridge_command.extend(["-p", name + ":=" + str(value)])
        chassis_bridge = ExecuteProcess(cmd=chassis_bridge_command, output="screen")
        # Integration owns one USB in the same process as Z1/cell control.
        # Standalone upstream entries keep their original bridge by default.
        owned_bridge_actions = ([] if os.environ.get("INTEGRATION_EXTERNAL_BRIDGE") == "1"
                                else [chassis_bridge])
        command_actions = [
            *[RegisterEventHandler(OnProcessExit(target_action=action,
                on_exit=[EmitEvent(event=Shutdown(reason="Wheeled command gate/USB bridge exited"))]))
                for action in [command_gate, *owned_bridge_actions]],
            command_gate, *owned_bridge_actions,
            Node(package="wheeled_nav", executable="wheeled_initial_pose_converter",
                name="wheeled_initial_pose_converter", output="screen", parameters=[{
                    "sensor_offset_x": ParameterValue(sensor_offset_x, value_type=float),
                    "sensor_offset_y": ParameterValue(sensor_offset_y, value_type=float),
                }]),
        ]
        terrain_action = Node(package="terrain_analysis", executable="terrainAnalysis",
            name="terrainAnalysis", output="screen", parameters=[wheel_module.wheeled_terrain_parameters(
                Path(get_package_share_directory("terrain_analysis")) / "launch" / "terrain_analysis.launch",
                wheeled_profile)])

        def launch_wheeled_livox(context):
            config_path, _, _ = _validate_wheeled_livox_config(
                LaunchConfiguration("wheeled_livox_config").perform(context))
            # Read the already-installed driver's own launch parameter list.
            # Keep its binary and every parameter except the device JSON path.
            original_path = Path(driver_launch.perform(context))
            spec = importlib.util.spec_from_file_location("wheeled_original_livox_launch", original_path)
            original = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(original)
            parameters = [dict(values) for values in original.livox_ros2_params]
            changed = 0
            for values in parameters:
                if "user_config_path" in values:
                    values["user_config_path"] = str(config_path)
                    changed += 1
            if changed != 1:
                raise ValueError("Installed MID360 launch has an unexpected device-config parameter layout")
            return [Node(package="livox_ros_driver2", executable="livox_ros_driver2_node",
                name="livox_lidar_publisher", output="screen", parameters=parameters,
                condition=IfCondition(LaunchConfiguration("start_livox_driver")))]

        driver_actions = [DeclareLaunchArgument("wheeled_livox_config",
            default_value=os.environ.get("WHEELED_LIVOX_CONFIG", str(
                Path(get_package_share_directory("wheeled_nav")) / "config" / "MID360_wheeled_config.json"))),
            OpaqueFunction(function=launch_wheeled_livox)]
    else:
        command_actions = [Node(
            package="go2_ground_nav", executable="go2_sport_command_gate",
            name="go2_sport_command_gate", output="screen", parameters=[gate_params])]
        terrain_action = IncludeLaunchDescription(XMLLaunchDescriptionSource(terrain_launch))
        driver_actions = [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(driver_launch),
            condition=IfCondition(LaunchConfiguration("start_livox_driver")))]

    def physical_default(argument, original):
        return str(wheeled_profile[argument]) if wheel_module is not None else original

    return LaunchDescription([
        DeclareLaunchArgument(
            "pcd_path",
            default_value=os.environ.get(
                "GO2_MAP_PATH",
                str(next((parent for parent in Path(__file__).resolve().parents
                          if (parent / "maps").is_dir() and (parent / "scripts").is_dir()),
                         Path(os.environ.get("GO2_PROJECT_ROOT", os.getcwd()))) /
                    "maps" / "clean_with_route.pcd"),
            ),
        ),
        DeclareLaunchArgument("enable_motion", default_value="false"),
        DeclareLaunchArgument("expectedSportPublishers", default_value="-1"),
        DeclareLaunchArgument("start_livox_driver", default_value="true"),
        DeclareLaunchArgument("start_rviz", default_value="true" if os.environ.get("DISPLAY") else "false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("sensorOffsetX", default_value=physical_default("sensor_offset_x", "0.22")),
        DeclareLaunchArgument("sensorOffsetY", default_value=physical_default("sensor_offset_y", "0.0")),
        DeclareLaunchArgument("robotGroundOffset", default_value=physical_default("robot_ground_offset", "0.50")),
        DeclareLaunchArgument("enable_gicp_refinement", default_value="false"),
        DeclareLaunchArgument("enable_periodic_check", default_value="false"),
        DeclareLaunchArgument("maxSpeed", default_value=physical_default("max_speed", "0.80" if optimized_mode else "0.50" if far_mode else "0.10")),
        DeclareLaunchArgument("maxYawRate", default_value=physical_default("max_yaw_rate", "1.00" if optimized_mode else "0.50" if far_mode else "0.20")),
        DeclareLaunchArgument("reverseDistanceLimit", default_value="1.0"),
        DeclareLaunchArgument("mid360Roll", default_value=physical_default("mid360_roll", "-0.013030358")),
        DeclareLaunchArgument("mid360Pitch", default_value=physical_default("mid360_pitch", "0.568011494")),
        DeclareLaunchArgument("mid360Yaw", default_value=physical_default("mid360_yaw", "0.0")),
        DeclareLaunchArgument("mid360X", default_value=physical_default("mid360_x", "0.0")),
        DeclareLaunchArgument("mid360Y", default_value=physical_default("mid360_y", "0.0")),
        DeclareLaunchArgument("mid360Z", default_value=physical_default("mid360_z", "0.0")),
        DeclareLaunchArgument("mid360_cloud_topic", default_value="/livox/lidar"),
        DeclareLaunchArgument("mid360_imu_topic", default_value="/livox/imu"),
        SetParameter(name="use_sim_time", value=ParameterValue(use_sim_time, value_type=bool)),
        *driver_actions,
        Node(
            package="transform_sensors", executable="livox_mid360_adapter",
            name="livox_mid360_adapter", output="screen",
            parameters=[{
                "input_cloud_topic": LaunchConfiguration("mid360_cloud_topic"),
                "input_imu_topic": LaunchConfiguration("mid360_imu_topic"),
                "output_cloud_topic": "/utlidar/transformed_cloud",
                "output_raw_imu_topic": "/utlidar/transformed_raw_imu",
                "output_imu_topic": "/utlidar/transformed_imu",
                "output_frame_id": "body",
                "roll": ParameterValue(LaunchConfiguration("mid360Roll"), value_type=float),
                "pitch": ParameterValue(LaunchConfiguration("mid360Pitch"), value_type=float),
                "yaw": ParameterValue(LaunchConfiguration("mid360Yaw"), value_type=float),
                "x": ParameterValue(LaunchConfiguration("mid360X"), value_type=float),
                "y": ParameterValue(LaunchConfiguration("mid360Y"), value_type=float),
                "z": ParameterValue(LaunchConfiguration("mid360Z"), value_type=float),
                "timestamp_is_absolute": True,
                "timestamp_scale_to_ms": 1.0e-6,
                "filter_livox_tags": True,
                "zero_linear_acceleration_for_slam": False,
                # Wheel masks use measured physical extents in this aligned
                # sensor frame. Other wheel profiles stay disabled by default;
                # the Go2 branch retains its existing adapter defaults.
                **(wheel_module.wheeled_self_filter_parameters(wheeled_profile)
                   if wheel_module is not None else {}),
            }],
        ),
        Node(
            package="point_lio_unilidar", executable="pointlio_mapping",
            name="laserMapping", output="screen",
            parameters=[point_lio_config, {
                "use_imu_as_input": False,
                "prop_at_freq_of_imu": True,
                "check_satu": True,
                # This shared entry uses the Python MID-360 adapter, which
                # rotates but preserves Livox acceleration in g. Point-LIO's
                # 9.81 / acc_norm normalization must convert that g input once.
                # Native/SI adapter entries keep their own configuration.
                "mapping.acc_norm": 1.0,
                "init_map_size": 10,
                "point_filter_num": 1,
                "space_down_sample": True,
                "filter_size_surf": 0.10,
                "filter_size_map": 0.10,
                "cube_side_length": 1000.0,
                "runtime_pos_log_enable": False,
                "pcd_save.pcd_save_en": False,
                "pcd_save.interval": -1,
                "publish.path_en": False,
                "publish.scan_publish_en": True,
                **({"common.con_frame": False, "common.cut_frame": False,
                    "point_filter_num": 2, "input.imu_queue_depth": 200}
                   if optimized_mode else {}),
                # Reduce Hybrid LIO work; the raw obstacle branch keeps its input.
                **({"point_filter_num": 4, "filter_size_surf": 0.15,
                    "filter_size_map": 0.15} if hybrid_mode else {}),
                **({"input.lidar_queue_depth": 2, "input.max_pending_lidar_frames": 2,
                    "diagnostics.latency_log_interval_sec": 2.0}
                   if wheel_module is not None else {}),
            }],
            remappings=[
                ("/cloud_registered", "/registered_scan_local"),
                ("/aft_mapped_to_init", "/state_estimation_local"),
                ("/path", "/point_lio/path"),
            ],
        ),
        Node(
            package="ndt_initial_localizer", executable="initial_localizer_node",
            name="ndt_initial_localizer", output="screen",
            parameters=[ndt_params],
        ),
        terrain_action,
        Node(
            package="far_pcd_terrain_adapter",
            executable="far_pcd_terrain_adapter_node",
            name="far_pcd_terrain_adapter", output="screen",
            parameters=[adapter_params],
        ),
        *navigation_actions,
        *command_actions,
        Node(
            package="rviz2", executable="rviz2", name="pcd_ground_grid_rviz",
            arguments=["-d", rviz_config], condition=IfCondition(start_rviz),
            # Remap only RViz's 2D tool, never the legacy sensor seed consumers.
            remappings=([("/initialpose", "/wheeled_nav/initialpose_base")]
                        if wheel_module is not None else []),
            output="screen",
        ),
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="aftMappedToSensor",
            arguments=["0", "0", "0", "0", "0", "0", "/aft_mapped", "/sensor"],
        ),
    ])
