"""MID-360 live-input harness for the standalone PCD matcher.

This launch starts only the sensor/local-odometry frontend required by the
matcher, the matcher itself, and RViz.  It deliberately excludes planners,
command gates, joystick control, and robot command publishers.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    localizer_share = FindPackageShare("ndt_initial_localizer")
    point_lio_share = FindPackageShare("point_lio_unilidar")

    map_path = LaunchConfiguration("map_path")
    config_file = LaunchConfiguration("config_file")
    start_livox_driver = LaunchConfiguration("start_livox_driver")
    start_rviz = LaunchConfiguration("start_rviz")
    mid360_cloud_topic = LaunchConfiguration("mid360_cloud_topic")
    mid360_imu_topic = LaunchConfiguration("mid360_imu_topic")
    mid360_roll = LaunchConfiguration("mid360_roll")
    mid360_pitch = LaunchConfiguration("mid360_pitch")
    mid360_yaw = LaunchConfiguration("mid360_yaw")
    mid360_x = LaunchConfiguration("mid360_x")
    mid360_y = LaunchConfiguration("mid360_y")
    mid360_z = LaunchConfiguration("mid360_z")

    livox_driver_launch = PathJoinSubstitution(
        [
            FindPackageShare("livox_ros_driver2"),
            "launch_ROS2",
            "pointcloud_MID360_launch.py",
        ]
    )
    point_lio_config = PathJoinSubstitution(
        [point_lio_share, "config", "mid360.yaml"]
    )
    rviz_config = PathJoinSubstitution(
        [localizer_share, "config", "ndt_initial_localizer.rviz"]
    )

    return LaunchDescription(
        [
            SetParameter(name="use_sim_time", value=False),
            DeclareLaunchArgument(
                "map_path",
                default_value=PathJoinSubstitution(
                    [point_lio_share, "PCD", "scans_localization_0p10.pcd"]
                ),
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value=PathJoinSubstitution(
                    [localizer_share, "config", "standalone_matcher.yaml"]
                ),
            ),
            DeclareLaunchArgument("start_livox_driver", default_value="true"),
            DeclareLaunchArgument("start_rviz", default_value="true"),
            DeclareLaunchArgument("mid360_cloud_topic", default_value="/livox/lidar"),
            DeclareLaunchArgument("mid360_imu_topic", default_value="/livox/imu"),
            DeclareLaunchArgument("mid360_roll", default_value="-0.013030358"),
            DeclareLaunchArgument("mid360_pitch", default_value="0.568011494"),
            DeclareLaunchArgument("mid360_yaw", default_value="0.0"),
            DeclareLaunchArgument("mid360_x", default_value="0.0"),
            DeclareLaunchArgument("mid360_y", default_value="0.0"),
            DeclareLaunchArgument("mid360_z", default_value="0.0"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(livox_driver_launch),
                condition=IfCondition(start_livox_driver),
            ),
            Node(
                package="transform_sensors",
                executable="livox_mid360_adapter",
                name="livox_mid360_adapter",
                output="screen",
                parameters=[
                    {
                        "input_cloud_topic": mid360_cloud_topic,
                        "input_imu_topic": mid360_imu_topic,
                        "output_cloud_topic": "/utlidar/transformed_cloud",
                        "output_raw_imu_topic": "/utlidar/transformed_raw_imu",
                        "output_imu_topic": "/utlidar/transformed_imu",
                        "output_frame_id": "body",
                        "roll": ParameterValue(mid360_roll, value_type=float),
                        "pitch": ParameterValue(mid360_pitch, value_type=float),
                        "yaw": ParameterValue(mid360_yaw, value_type=float),
                        "x": ParameterValue(mid360_x, value_type=float),
                        "y": ParameterValue(mid360_y, value_type=float),
                        "z": ParameterValue(mid360_z, value_type=float),
                        "timestamp_is_absolute": True,
                        "timestamp_scale_to_ms": 1.0e-6,
                        "filter_livox_tags": True,
                        "zero_linear_acceleration_for_slam": False,
                    }
                ],
            ),
            Node(
                package="point_lio_unilidar",
                executable="pointlio_mapping",
                name="laserMapping",
                output="screen",
                parameters=[
                    point_lio_config,
                    {
                        "use_imu_as_input": False,
                        "prop_at_freq_of_imu": True,
                        "check_satu": True,
                        "init_map_size": 10,
                        "point_filter_num": 1,
                        "space_down_sample": True,
                        "filter_size_surf": 0.1,
                        "filter_size_map": 0.1,
                        "cube_side_length": 1000.0,
                        "runtime_pos_log_enable": False,
                        "pcd_save.pcd_save_en": False,
                        "pcd_save.interval": -1,
                    },
                ],
                remappings=[
                    ("/cloud_registered", "/registered_scan_local"),
                    ("/aft_mapped_to_init", "/state_estimation_local"),
                ],
            ),
            Node(
                package="ndt_initial_localizer",
                executable="initial_localizer_node",
                name="standalone_pcd_matcher",
                output="screen",
                parameters=[
                    config_file,
                    {
                        "map.pcd_path": ParameterValue(map_path, value_type=str),
                        "planner_map.enabled": False,
                        "map.publish_raw_map": False,
                        "periodic_check.enabled": False,
                    },
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="standalone_matcher_rviz",
                output="screen",
                arguments=["-d", rviz_config],
                condition=IfCondition(start_rviz),
            ),
        ]
    )
