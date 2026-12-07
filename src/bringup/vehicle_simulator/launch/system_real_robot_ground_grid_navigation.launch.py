"""Lightweight outdoor ground navigation; no FAR/localPlanner/pathFollower.

Motion is disabled by default.  A shadow launch advertises no Go2 Sport request
publisher.  Keep the old outdoor launch untouched as a rollback path.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    enable_motion = LaunchConfiguration("enable_motion")
    start_driver = LaunchConfiguration("start_livox_driver")
    start_map_recorder = LaunchConfiguration("start_map_recorder")
    start_rviz = LaunchConfiguration("start_rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    sensor_offset_x = LaunchConfiguration("sensorOffsetX")
    sensor_offset_y = LaunchConfiguration("sensorOffsetY")
    max_speed = LaunchConfiguration("maxSpeed")
    max_yaw_rate = LaunchConfiguration("maxYawRate")
    expected_sport_publishers = LaunchConfiguration("expectedSportPublishers")
    mid360_roll = LaunchConfiguration("mid360Roll")
    mid360_pitch = LaunchConfiguration("mid360Pitch")
    mid360_yaw = LaunchConfiguration("mid360Yaw")
    mid360_x = LaunchConfiguration("mid360X")
    mid360_y = LaunchConfiguration("mid360Y")
    mid360_z = LaunchConfiguration("mid360Z")
    map_output_path = LaunchConfiguration("map_output_path")

    driver_launch = PathJoinSubstitution(
        [FindPackageShare("livox_ros_driver2"), "launch_ROS2", "pointcloud_MID360_launch.py"]
    )
    point_lio_config = PathJoinSubstitution(
        [FindPackageShare("point_lio_unilidar"), "config", "mid360.yaml"]
    )
    online_mapping_config = PathJoinSubstitution(
        [FindPackageShare("online_mapping_navigation"), "config", "outdoor_online_mapping.yaml"]
    )
    ground_nav_config = os.path.join(
        get_package_share_directory("go2_ground_nav"), "config", "outdoor_ground_nav.yaml"
    )
    with open(ground_nav_config, "r", encoding="utf-8") as source:
        ground_defaults = yaml.safe_load(source)
    ground_params = dict(ground_defaults["go2_grid_planner"]["ros__parameters"])
    ground_params.update({
        "robot.sensor_offset_x": ParameterValue(sensor_offset_x, value_type=float),
        "robot.sensor_offset_y": ParameterValue(sensor_offset_y, value_type=float),
        "control.max_speed": ParameterValue(max_speed, value_type=float),
        "control.max_yaw_rate": ParameterValue(max_yaw_rate, value_type=float),
    })
    gate_params = dict(ground_defaults["go2_sport_command_gate"]["ros__parameters"])
    gate_params.update({
        "enable_motion": ParameterValue(enable_motion, value_type=bool),
        "expected_existing_sport_publishers": ParameterValue(
            expected_sport_publishers, value_type=int
        ),
        "max_speed": ParameterValue(max_speed, value_type=float),
        "max_yaw_rate": ParameterValue(max_yaw_rate, value_type=float),
    })
    terrain_launch = PathJoinSubstitution(
        [FindPackageShare("terrain_analysis"), "launch", "terrain_analysis.launch"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("vehicle_simulator"), "rviz", "ground_grid_readonly.rviz"]
    )

    return LaunchDescription([
        DeclareLaunchArgument("enable_motion", default_value="false"),
        DeclareLaunchArgument("start_livox_driver", default_value="true"),
        DeclareLaunchArgument("start_map_recorder", default_value="false"),
        DeclareLaunchArgument("start_rviz", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("sensorOffsetX", default_value="0.22"),
        DeclareLaunchArgument("sensorOffsetY", default_value="0.0"),
        DeclareLaunchArgument("maxSpeed", default_value="0.20"),
        DeclareLaunchArgument("maxYawRate", default_value="0.35"),
        DeclareLaunchArgument("expectedSportPublishers", default_value="-1"),
        DeclareLaunchArgument("mid360Roll", default_value="-0.013030358"),
        DeclareLaunchArgument("mid360Pitch", default_value="0.568011494"),
        DeclareLaunchArgument("mid360Yaw", default_value="0.0"),
        DeclareLaunchArgument("mid360X", default_value="0.0"),
        DeclareLaunchArgument("mid360Y", default_value="0.0"),
        DeclareLaunchArgument("mid360Z", default_value="0.0"),
        DeclareLaunchArgument("mid360_cloud_topic", default_value="/livox/lidar"),
        DeclareLaunchArgument("mid360_imu_topic", default_value="/livox/imu"),
        DeclareLaunchArgument(
            "map_output_path",
            default_value=os.environ.get("ONLINE_MAP_OUTPUT_PATH", "/tmp/go2_online_map_latest.pcd"),
        ),
        SetParameter(name="use_sim_time", value=ParameterValue(use_sim_time, value_type=bool)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(driver_launch),
            condition=IfCondition(start_driver),
        ),
        Node(
            package="transform_sensors",
            executable="livox_mid360_adapter",
            name="livox_mid360_adapter",
            output="screen",
            parameters=[{
                "input_cloud_topic": LaunchConfiguration("mid360_cloud_topic"),
                "input_imu_topic": LaunchConfiguration("mid360_imu_topic"),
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
            }],
        ),
        Node(
            package="point_lio_unilidar",
            executable="pointlio_mapping",
            name="laserMapping",
            output="screen",
            parameters=[point_lio_config, {
                "use_imu_as_input": False,
                "prop_at_freq_of_imu": True,
                "check_satu": True,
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
            }],
            remappings=[
                ("/cloud_registered", "/registered_scan"),
                ("/aft_mapped_to_init", "/state_estimation"),
                ("/path", "/point_lio/path"),
            ],
        ),
        Node(
            package="online_mapping_navigation",
            executable="online_mapping_health_monitor",
            name="online_mapping_health_monitor",
            output="screen",
            parameters=[online_mapping_config],
        ),
        Node(
            package="online_mapping_navigation",
            executable="online_map_recorder",
            name="online_map_recorder",
            condition=IfCondition(start_map_recorder),
            output="screen",
            parameters=[online_mapping_config, {"output_file": map_output_path}],
        ),
        IncludeLaunchDescription(XMLLaunchDescriptionSource(terrain_launch)),
        Node(
            package="go2_ground_nav",
            executable="go2_grid_planner",
            name="go2_grid_planner",
            output="screen",
            parameters=[ground_params],
        ),
        Node(
            package="go2_ground_nav",
            executable="go2_sport_command_gate",
            name="go2_sport_command_gate",
            output="screen",
            parameters=[gate_params],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="ground_nav_rviz",
            output="screen",
            arguments=["-d", rviz_config],
            condition=IfCondition(start_rviz),
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="mapToCameraInit",
            arguments=["0", "0", "0", "0", "0", "0", "/map", "/camera_init"],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="aftMappedToSensor",
            arguments=["0", "0", "0", "0", "0", "0", "/aft_mapped", "/sensor"],
        ),
    ])
