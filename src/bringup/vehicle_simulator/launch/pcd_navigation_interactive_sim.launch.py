"""Interactive RViz / existing-PCD navigation, with localhost-only fake Sport.

No LiDAR driver, SLAM, localization backend or real vehicle launch is included.
The same PCD adapter, grid planner and Sport gate used by navigation run against
a deliberately idealized two-dimensional kinematic simulator.  The gate's
Sport publisher is always remapped to a simulation-only topic.
"""

import datetime
import hashlib
import importlib.util
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


_far_profile_spec = importlib.util.spec_from_file_location(
    "pcd_far_navigation_profile", Path(__file__).resolve().with_name("pcd_far_navigation_profile.py"))
if _far_profile_spec is None or _far_profile_spec.loader is None:
    raise RuntimeError("Cannot load shared FAR navigation profile")
_far_profile = importlib.util.module_from_spec(_far_profile_spec)
_far_profile_spec.loader.exec_module(_far_profile)


def _flatten(values, prefix=""):
    result = {}
    for key, value in values.items():
        if isinstance(value, dict):
            result.update(_flatten(value, prefix + key + "."))
        else:
            result[prefix + key] = value
    return result


def _load_parameters(package, filename, node):
    path = os.path.join(get_package_share_directory(package), "config", filename)
    with open(path, "r", encoding="utf-8") as source:
        return _flatten(yaml.safe_load(source)[node]["ros__parameters"])


def _project_directory():
    """Find the unpacked project from both source and copied colcon installs."""
    configured = os.environ.get("GO2_PROJECT_ROOT")
    if configured:
        project = Path(configured).expanduser().resolve()
        if not project.is_dir():
            raise RuntimeError("GO2_PROJECT_ROOT does not exist: " + str(project))
        return str(project)
    locations = (Path(__file__).resolve(),
                 Path(get_package_share_directory("vehicle_simulator")).resolve())
    for location in locations:
        for candidate in (location, *location.parents):
            if (candidate / "scripts").is_dir() and (candidate / "maps").is_dir():
                return str(candidate)
    raise RuntimeError("Cannot locate unpacked project; export GO2_PROJECT_ROOT=<project directory>")


def _v10_reference():
    project = Path(__file__).resolve().parents[4]
    prefix = project / ".deploy/pcd_ground_grid_v10_reference_install"
    entries = {
        "adapter": ("far_pcd_terrain_adapter/lib/far_pcd_terrain_adapter/far_pcd_terrain_adapter_node",
                    "858cc8c950f788b5ba68a35c832f70baaaa4fb39ed67a07e70c905175aa7bdc3"),
        "planner": ("go2_ground_nav/lib/go2_ground_nav/go2_grid_planner",
                    "9ca7922826b5c8f623c941f53ae5a2f7da29e10644183c89cc325773d77c65a6"),
        "bridge": ("go2_ground_nav/lib/go2_ground_nav/go2_map_goal_bridge",
                   "46fb1fcb47ac4aaeccdb7e21caad31299e58f3564936fa0d73d633912a4190f0"),
        "gate": ("go2_ground_nav/lib/go2_ground_nav/go2_sport_command_gate",
                 "2f0a7693ada636464d67e2c389514d85b65bda1deabdcda2168d2162f8bfbbe8"),
    }
    executables = {}
    for key, (filename, checksum) in entries.items():
        path = prefix / filename
        if not path.is_file() or not os.access(str(path), os.X_OK):
            raise RuntimeError("Missing frozen v10 executable: " + str(path))
        if hashlib.sha256(path.read_bytes()).hexdigest() != checksum:
            raise RuntimeError("Frozen v10 executable differs from historical manifest: " + key)
        executables[key] = str(path)
    template = project / "src/navigation/go2_ground_nav/config/v10_reference_parameters.yaml"
    data = template.read_bytes()
    if hashlib.sha256(data).hexdigest() != "3fa3507e5364248e422c0c5aa512345d94d986010d35a2ccecc4e7faec70ea12":
        raise RuntimeError("v10 reference parameter template changed")
    return yaml.safe_load(data), executables


def _launch_simulation(context, far_mode=False, v10_mode=False):
    if far_mode and v10_mode:
        raise RuntimeError("FAR and v10 modes are mutually exclusive")
    # Enforce isolation even if somebody skips the guarded shell entry.
    if os.environ.get("RMW_IMPLEMENTATION") != "rmw_fastrtps_cpp":
        raise RuntimeError("PCD simulation requires RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("PCD simulation requires ROS_LOCALHOST_ONLY=1")
    try:
        domain = int(os.environ.get("ROS_DOMAIN_ID", "-1"))
    except ValueError:
        raise RuntimeError("PCD simulation requires a numeric private ROS_DOMAIN_ID")
    if not 166 <= domain <= 199:
        raise RuntimeError("PCD simulation permits only private ROS_DOMAIN_ID 166..199")

    profile = LaunchConfiguration("profile").perform(context)
    if profile not in ("standard", "competition"):
        raise RuntimeError("profile must be standard or competition")
    if v10_mode and profile != "standard":
        raise RuntimeError("Historical v10 comparison requires profile=standard")
    pcd_path = os.path.abspath(LaunchConfiguration("pcd_path").perform(context))
    if not os.path.isfile(pcd_path) or not os.access(pcd_path, os.R_OK):
        raise RuntimeError("PCD file does not exist or is unreadable: " + pcd_path)
    if not pcd_path.lower().endswith(".pcd"):
        raise RuntimeError("The layered adapter requires an existing .pcd file")

    share = get_package_share_directory("go2_ground_nav")
    reference, reference_executables = _v10_reference() if v10_mode else (None, {})
    with open(os.path.join(share, "config", "pcd_navigation_overrides.yaml"),
              "r", encoding="utf-8") as source:
        overrides = yaml.safe_load(source)
    if profile == "competition":
        with open(os.path.join(share, "config", "pcd_competition_overrides.yaml"),
                  "r", encoding="utf-8") as source:
            competition = yaml.safe_load(source)
        for component in ("adapter", "planner"):
            overrides[component].update(competition[component])

    def floating(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    adapter = (dict(reference["far_pcd_terrain_adapter"]["ros__parameters"]) if v10_mode else
               _load_parameters("far_pcd_terrain_adapter", "far_pcd_terrain_adapter.yaml", "far_pcd_terrain_adapter"))
    if not v10_mode:
        adapter.update(overrides["adapter"])
    adapter.update({
        "map.pcd_path": pcd_path,
        "map.publish_full_map": True,
        "layer_tracking.sensor_offset_x": floating("sensor_offset_x"),
        "layer_tracking.sensor_offset_y": 0.0,
        "layer_tracking.robot_ground_offset": floating("robot_ground_offset"),
        "global_route.publish_guide_waypoint": False,
        # Ideal synthetic observations need short tails when boxes are dragged
        # or deleted. Real-robot persistence remains in the original config.
        "dynamic_obstacles.persistence_sec": adapter["dynamic_obstacles.persistence_sec"] if v10_mode else 0.8,
        "use_sim_time": False,
    })
    if far_mode:
        _far_profile.apply_far_adapter_profile(adapter)
    planner = (dict(reference["go2_grid_planner"]["ros__parameters"]) if v10_mode else
               _load_parameters("go2_ground_nav", "outdoor_ground_nav.yaml", "go2_grid_planner"))
    if not v10_mode:
        planner.update(overrides["planner"])
    planner.update({
        "robot.sensor_offset_x": floating("sensor_offset_x"),
        "robot.sensor_offset_y": 0.0,
        "control.max_speed": floating("max_speed"),
        "control.max_yaw_rate": floating("max_yaw_rate"),
        "use_sim_time": False,
    })
    if far_mode:
        _far_profile.apply_far_planner_profile(
            planner, profile, LaunchConfiguration("max_speed").perform(context),
            floating("reverse_distance_limit"))
    gate = (dict(reference["go2_sport_command_gate"]["ros__parameters"]) if v10_mode else
            _load_parameters("go2_ground_nav", "outdoor_ground_nav.yaml", "go2_sport_command_gate"))
    gate.update({
        # This is fake motion only: there is no launch option to undo the remap.
        "enable_motion": True,
        "expected_existing_sport_publishers": 0,
        "max_speed": floating("max_speed"),
        "max_yaw_rate": floating("max_yaw_rate"),
        "use_sim_time": False,
    })
    simulator = {
        name: floating(name) for name in (
            "start_x", "start_y", "start_yaw", "ground_z", "sensor_offset_x",
            "robot_ground_offset", "observation_radius", "simulation_speed")
    }
    simulator.update({
        "max_speed": floating("max_speed"),
        "max_yaw_rate": floating("max_yaw_rate"),
        "planning_radius": float(planner["grid.inflation_radius"]),
        "algorithm_label": "v10 standard / grid A*" if v10_mode else
                           ("v22 FAR / " + profile if far_mode else ""),
        "require_obstacle_source": True,
        "profile": profile,
        "require_initial_pose": ParameterValue(
            LaunchConfiguration("require_initial_pose"), value_type=bool),
        "output_directory": ParameterValue(LaunchConfiguration("output_directory"), value_type=str),
        "use_sim_time": False,
    })
    rviz_config = os.path.join(get_package_share_directory("vehicle_simulator"),
                               "rviz", "pcd_far_navigation_interactive_sim.rviz" if far_mode
                               else "pcd_navigation_interactive_sim.rviz")
    simulator_node = Node(
        package="go2_ground_nav", executable="pcd_navigation_interactive_sim.py",
        name="pcd_navigation_interactive_sim", output="screen", parameters=[simulator])
    obstacles_node = Node(
        package="go2_ground_nav", executable="pcd_sim_obstacles.py",
        name="pcd_sim_obstacles", output="screen", parameters=[{"ground_z": floating("ground_z")}])
    rviz_node = Node(
        package="rviz2", executable="rviz2", name="rviz2", output="screen",
        arguments=["-d", rviz_config], condition=IfCondition(LaunchConfiguration("start_rviz")))
    if far_mode:
        far_parameters = _load_parameters("far_planner", "pcd_interactive_sim.yaml", "far_planner")
        _far_profile.apply_far_native_profile(
            far_parameters, floating("sensor_offset_x"), floating("robot_ground_offset"),
            planner["grid.inflation_radius"])
        route_nodes = [
            Node(package="go2_ground_nav", executable="pcd_far_sim_bridge.py",
                 name="pcd_far_sim_bridge", output="screen",
                 parameters=[{"robot_ground_offset": floating("robot_ground_offset")}]),
            Node(package="far_planner", executable="far_planner", name="far_planner",
                 output="screen", parameters=[far_parameters],
                 remappings=[("/odom_world", "/state_estimation"),
                             ("/terrain_cloud", "/far_sim/terrain_snapshot"),
                             ("/terrain_local_cloud", "/terrain_map"),
                             ("/scan_cloud", "/simulation/observed_cloud")]),
        ]
    else:
        route_nodes = [Node(package=None if v10_mode else "go2_ground_nav",
                            executable=reference_executables["bridge"] if v10_mode else "go2_map_goal_bridge",
                            name="go2_map_goal_bridge", output="screen",
                            parameters=[{"use_sim_time": False}])]
    return [
        # Closing the interactive window also closes the private fake stack;
        # an exited simulator must not leave active fake navigation nodes behind.
        RegisterEventHandler(OnProcessExit(
            target_action=rviz_node,
            on_exit=[EmitEvent(event=Shutdown(reason="RViz simulation window closed"))])),
        RegisterEventHandler(OnProcessExit(
            target_action=simulator_node,
            on_exit=[EmitEvent(event=Shutdown(reason="PCD simulator process exited"))])),
        RegisterEventHandler(OnProcessExit(
            target_action=obstacles_node,
            on_exit=[EmitEvent(event=Shutdown(reason="Simulation obstacle source exited"))])),
        obstacles_node,
        simulator_node,
        *[RegisterEventHandler(OnProcessExit(
            target_action=node,
            on_exit=[EmitEvent(event=Shutdown(reason="Route planner/bridge process exited"))]))
            for node in route_nodes],
        Node(package=None if v10_mode else "far_pcd_terrain_adapter",
             executable=reference_executables["adapter"] if v10_mode else "far_pcd_terrain_adapter_node",
             name="far_pcd_terrain_adapter", output="screen", parameters=[adapter]),
        *route_nodes,
        Node(package=None if v10_mode else "go2_ground_nav",
             executable=reference_executables["planner"] if v10_mode else "go2_grid_planner",
             name="go2_grid_planner", output="screen", parameters=[planner]),
        Node(package=None if v10_mode else "go2_ground_nav",
             executable=reference_executables["gate"] if v10_mode else "go2_sport_command_gate",
             name="go2_sport_command_gate", output="screen", parameters=[gate],
             remappings=[("/api/sport/request", "/simulation_only/sport_request")]),
        rviz_node,
    ]


def generate_launch_description(far_mode=False, v10_mode=False):
    project = _project_directory()
    china_now = datetime.datetime.utcnow() + datetime.timedelta(hours=8)
    defaults = {
        "profile": "standard" if v10_mode else "competition",
        "pcd_path": os.environ.get("GO2_MAP_PATH", os.path.join(project, "maps", "clean_with_route.pcd")),
        "start_rviz": "true" if os.environ.get("DISPLAY") else "false",
        "start_x": "0.0", "start_y": "0.0", "start_yaw": "0.0",
        "ground_z": "-0.625", "sensor_offset_x": "0.22", "robot_ground_offset": "0.50",
        "require_initial_pose": "true", "observation_radius": "4.0",
        "max_speed": "0.10", "max_yaw_rate": "0.20",
        "simulation_speed": "3.0",
        "reverse_distance_limit": "1.0",
        "output_directory": os.path.join(
            project, "results", "rviz_pcd_sim_" + china_now.strftime("%Y%m%d_%H%M%S_%f")),
    }
    declarations = [DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()]
    return LaunchDescription(declarations + [OpaqueFunction(
        function=lambda context: _launch_simulation(context, far_mode=far_mode, v10_mode=v10_mode))])
