"""Run only the PCD-to-local-submap matcher.

This launch file deliberately does not start a lidar driver, local odometry,
RViz, a planner, a command gate, or any robot-control node.  Those components
must be connected through the declared topic and frame arguments.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    matcher_share = FindPackageShare("ndt_initial_localizer")

    map_path = LaunchConfiguration("map_path")
    config_file = LaunchConfiguration("config_file")
    input_cloud = LaunchConfiguration("input_cloud")
    input_odometry = LaunchConfiguration("input_odometry")
    input_initial_pose = LaunchConfiguration("input_initial_pose")
    output_cloud = LaunchConfiguration("output_cloud")
    output_odometry = LaunchConfiguration("output_odometry")
    output_ready = LaunchConfiguration("output_ready")
    output_status = LaunchConfiguration("output_status")
    map_frame = LaunchConfiguration("map_frame")
    local_frame = LaunchConfiguration("local_frame")
    robot_frame = LaunchConfiguration("robot_frame")
    registration_backend = LaunchConfiguration("registration_backend")
    require_manual_confirmation = LaunchConfiguration("require_manual_confirmation")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map_path",
                default_value="",
                description="Absolute path to the prebuilt global PCD map.",
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value=PathJoinSubstitution(
                    [matcher_share, "config", "standalone_matcher.yaml"]
                ),
            ),
            DeclareLaunchArgument("input_cloud", default_value="/registered_scan_local"),
            DeclareLaunchArgument("input_odometry", default_value="/state_estimation_local"),
            DeclareLaunchArgument("input_initial_pose", default_value="/initialpose"),
            DeclareLaunchArgument("output_cloud", default_value="/registered_scan"),
            DeclareLaunchArgument("output_odometry", default_value="/state_estimation"),
            DeclareLaunchArgument("output_ready", default_value="/localization_ready"),
            DeclareLaunchArgument("output_status", default_value="/localization_status"),
            DeclareLaunchArgument("map_frame", default_value="map"),
            DeclareLaunchArgument("local_frame", default_value="camera_init"),
            DeclareLaunchArgument("robot_frame", default_value="aft_mapped"),
            DeclareLaunchArgument("registration_backend", default_value="ndt_omp"),
            DeclareLaunchArgument("require_manual_confirmation", default_value="false"),
            Node(
                package="ndt_initial_localizer",
                executable="initial_localizer_node",
                name="standalone_pcd_matcher",
                output="screen",
                parameters=[
                    config_file,
                    {
                        "map.pcd_path": ParameterValue(map_path, value_type=str),
                        "map.frame_id": ParameterValue(map_frame, value_type=str),
                        "topics.local_cloud": ParameterValue(input_cloud, value_type=str),
                        "topics.local_odometry": ParameterValue(input_odometry, value_type=str),
                        "topics.initial_pose": ParameterValue(input_initial_pose, value_type=str),
                        "topics.global_cloud": ParameterValue(output_cloud, value_type=str),
                        "topics.global_odometry": ParameterValue(output_odometry, value_type=str),
                        "topics.ready": ParameterValue(output_ready, value_type=str),
                        "topics.status": ParameterValue(output_status, value_type=str),
                        "frames.local": ParameterValue(local_frame, value_type=str),
                        "frames.robot": ParameterValue(robot_frame, value_type=str),
                        "registration.backend": ParameterValue(
                            registration_backend, value_type=str
                        ),
                        "confirmation.require_manual_confirmation": ParameterValue(
                            require_manual_confirmation, value_type=bool
                        ),
                        # Hard isolation boundary for the standalone entrypoint.
                        "planner_map.enabled": False,
                        "map.publish_raw_map": False,
                        "periodic_check.enabled": False,
                    },
                ],
            ),
        ]
    )
