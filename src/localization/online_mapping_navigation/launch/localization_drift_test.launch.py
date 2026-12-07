import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    mapping_launch = os.path.join(
        get_package_share_directory("point_lio_unilidar"),
        "launch",
        "mapping_mid360.launch",
    )

    start_livox_driver = LaunchConfiguration("start_livox_driver")
    start_rviz = LaunchConfiguration("start_rviz")
    report_path = LaunchConfiguration("report_path")
    sample_window_sec = LaunchConfiguration("sample_window_sec")
    minimum_samples = LaunchConfiguration("minimum_samples")
    minimum_path_step = LaunchConfiguration("minimum_path_step")
    maximum_path_step = LaunchConfiguration("maximum_path_step")
    roll = LaunchConfiguration("mid360Roll")
    pitch = LaunchConfiguration("mid360Pitch")
    yaw = LaunchConfiguration("mid360Yaw")
    x = LaunchConfiguration("mid360X")
    y = LaunchConfiguration("mid360Y")
    z = LaunchConfiguration("mid360Z")

    return LaunchDescription([
        DeclareLaunchArgument("start_livox_driver", default_value="true"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument(
            "report_path", default_value="/tmp/go2_localization_drift.json"
        ),
        DeclareLaunchArgument("sample_window_sec", default_value="5.0"),
        DeclareLaunchArgument("minimum_samples", default_value="10"),
        DeclareLaunchArgument("minimum_path_step", default_value="0.005"),
        DeclareLaunchArgument("maximum_path_step", default_value="0.50"),
        DeclareLaunchArgument("mid360Roll", default_value="-0.013030358"),
        DeclareLaunchArgument("mid360Pitch", default_value="0.568011494"),
        DeclareLaunchArgument("mid360Yaw", default_value="0.0"),
        DeclareLaunchArgument("mid360X", default_value="0.0"),
        DeclareLaunchArgument("mid360Y", default_value="0.0"),
        DeclareLaunchArgument("mid360Z", default_value="0.0"),

        # This is intentionally the standalone Point-LIO chain. It does not
        # start NDT, ArUco, a static PCD, FAR, local planning, or Go2 commands.
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(mapping_launch),
            launch_arguments={
                "rviz": start_rviz,
                "start_livox_driver": start_livox_driver,
                "pcd_save_en": "false",
                "publish_path": "true",
                "roll": roll,
                "pitch": pitch,
                "yaw": yaw,
                "x": x,
                "y": y,
                "z": z,
            }.items(),
        ),
        Node(
            package="online_mapping_navigation",
            executable="localization_drift_monitor",
            name="localization_drift_monitor",
            output="screen",
            parameters=[{
                "odometry_topic": "/state_estimation",
                "report_path": report_path,
                "sample_window_sec": ParameterValue(
                    sample_window_sec, value_type=float
                ),
                "minimum_samples": ParameterValue(minimum_samples, value_type=int),
                "minimum_path_step": ParameterValue(
                    minimum_path_step, value_type=float
                ),
                "maximum_path_step": ParameterValue(
                    maximum_path_step, value_type=float
                ),
            }],
        ),
    ])
