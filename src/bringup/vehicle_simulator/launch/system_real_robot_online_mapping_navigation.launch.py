"""Outdoor real-robot bringup for continuous Point-LIO mapping and navigation.

This launch deliberately has no NDT/PCD dependency.  Point-LIO owns the local
``camera_init`` frame while FAR consumes the incrementally observed terrain and
builds a visibility graph as the robot moves.  The health monitor is the only
source of ``/localization_ready`` in this mode; the command gate therefore
fails closed if the SLAM inputs stop or the odometry jumps.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sensor_offset_x = LaunchConfiguration("sensorOffsetX")
    sensor_offset_y = LaunchConfiguration("sensorOffsetY")
    camera_offset_z = LaunchConfiguration("cameraOffsetZ")
    max_speed = LaunchConfiguration("maxSpeed")
    yaw_rate_gain = LaunchConfiguration("yawRateGain")
    max_yaw_rate = LaunchConfiguration("maxYawRate")
    max_yaw_accel = LaunchConfiguration("maxYawAccel")
    yaw_rate_deadband = LaunchConfiguration("yawRateDeadband")
    autonomy_mode = LaunchConfiguration("autonomyMode")
    autonomy_speed = LaunchConfiguration("autonomySpeed")
    robot_ground_offset = LaunchConfiguration("robotGroundOffset")
    check_terrain_conn = LaunchConfiguration("checkTerrainConn")
    start_livox_driver = LaunchConfiguration("start_livox_driver")
    start_map_recorder = LaunchConfiguration("start_map_recorder")
    start_rviz = LaunchConfiguration("start_rviz")
    mid360_cloud_topic = LaunchConfiguration("mid360_cloud_topic")
    mid360_imu_topic = LaunchConfiguration("mid360_imu_topic")
    mid360_roll = LaunchConfiguration("mid360Roll")
    mid360_pitch = LaunchConfiguration("mid360Pitch")
    mid360_yaw = LaunchConfiguration("mid360Yaw")
    mid360_x = LaunchConfiguration("mid360X")
    mid360_y = LaunchConfiguration("mid360Y")
    mid360_z = LaunchConfiguration("mid360Z")
    map_output_path = LaunchConfiguration("map_output_path")

    livox_driver_launch = PathJoinSubstitution(
        [FindPackageShare("livox_ros_driver2"), "launch_ROS2", "pointcloud_MID360_launch.py"]
    )
    point_lio_share = FindPackageShare("point_lio_unilidar")
    online_mapping_share = FindPackageShare("online_mapping_navigation")
    local_planner_launch = PathJoinSubstitution(
        [FindPackageShare("local_planner"), "launch", "local_planner.launch"]
    )
    terrain_analysis_launch = PathJoinSubstitution(
        [FindPackageShare("terrain_analysis"), "launch", "terrain_analysis.launch"]
    )
    terrain_analysis_ext_launch = PathJoinSubstitution(
        [FindPackageShare("terrain_analysis_ext"), "launch", "terrain_analysis_ext.launch"]
    )
    graph_decoder_launch = PathJoinSubstitution(
        [FindPackageShare("graph_decoder"), "launch", "decoder.launch"]
    )
    point_lio_config = PathJoinSubstitution([point_lio_share, "config", "mid360.yaml"])
    online_mapping_config = PathJoinSubstitution(
        [online_mapping_share, "config", "outdoor_online_mapping.yaml"]
    )
    far_planner_config = PathJoinSubstitution(
        [FindPackageShare("far_planner"), "config", "default.yaml"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("far_planner"), "rviz", "default.rviz"]
    )

    default_output_path = os.environ.get(
        "ONLINE_MAP_OUTPUT_PATH", "/tmp/go2_online_map_latest.pcd"
    )

    return LaunchDescription([
        SetParameter(name="use_sim_time", value=False),
        DeclareLaunchArgument("sensorOffsetX", default_value="0.22"),
        DeclareLaunchArgument("sensorOffsetY", default_value="0.00"),
        DeclareLaunchArgument("cameraOffsetZ", default_value="0.00"),
        DeclareLaunchArgument(
            "maxSpeed",
            default_value="1.0",
            description="Local path follower speed scale in m/s; no outdoor low-speed cap",
        ),
        DeclareLaunchArgument("yawRateGain", default_value="1.25"),
        DeclareLaunchArgument("maxYawRate", default_value="45.0"),
        DeclareLaunchArgument("maxYawAccel", default_value="180.0"),
        DeclareLaunchArgument("yawRateDeadband", default_value="2.0"),
        DeclareLaunchArgument(
            "autonomyMode",
            default_value="true",
            description="Enable local path following after the online health gate is ready",
        ),
        DeclareLaunchArgument(
            "autonomySpeed",
            default_value="1.0",
            description="Normal autonomous navigation target speed in m/s",
        ),
        DeclareLaunchArgument(
            "robotGroundOffset",
            default_value="0.50",
            description="Point-LIO camera_init origin height above the ground in metres",
        ),
        DeclareLaunchArgument("checkTerrainConn", default_value="true"),
        DeclareLaunchArgument("start_livox_driver", default_value="true"),
        DeclareLaunchArgument("start_map_recorder", default_value="true"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument("mid360_cloud_topic", default_value="/livox/lidar"),
        DeclareLaunchArgument("mid360_imu_topic", default_value="/livox/imu"),
        # The yaw is intentionally unchanged.  Roll/pitch are the calibrated
        # sensor-to-body values used by the current MID-360 adapter.
        DeclareLaunchArgument("mid360Roll", default_value="-0.013030358"),
        DeclareLaunchArgument("mid360Pitch", default_value="0.568011494"),
        DeclareLaunchArgument("mid360Yaw", default_value="0.0"),
        DeclareLaunchArgument("mid360X", default_value="0.0"),
        DeclareLaunchArgument("mid360Y", default_value="0.0"),
        DeclareLaunchArgument("mid360Z", default_value="0.0"),
        DeclareLaunchArgument(
            "map_output_path",
            default_value=default_output_path,
            description="PCD path used by /online_map/save",
        ),

        Node(
            package="joy",
            executable="joy_node",
            name="ps3_joy",
            output="screen",
            parameters=[{"dev": "/dev/input/js0", "deadzone": 0.12, "autorepeat_rate": 0.0}],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(livox_driver_launch),
            condition=IfCondition(start_livox_driver),
        ),
        Node(
            package="transform_sensors",
            executable="livox_mid360_adapter",
            name="livox_mid360_adapter",
            output="screen",
            parameters=[{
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

        # Online Point-LIO health is intentionally independent of NDT.  It
        # publishes a transient Bool so late-starting consumers get the state,
        # and the command gate also enforces a heartbeat timeout below.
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
            output="screen",
            condition=IfCondition(start_map_recorder),
            parameters=[online_mapping_config, {"output_file": map_output_path}],
        ),

        IncludeLaunchDescription(XMLLaunchDescriptionSource(terrain_analysis_launch)),
        IncludeLaunchDescription(
            XMLLaunchDescriptionSource(terrain_analysis_ext_launch),
            launch_arguments={"checkTerrainConn": check_terrain_conn}.items(),
        ),
        Node(
            package="far_planner",
            executable="far_planner",
            name="far_planner",
            output="screen",
            parameters=[far_planner_config, {
                "main_run_freq": 5.0,
                "is_static_env": False,
                "input_voxel_filter_enabled": True,
                "robot_dim": 0.45,
                "util/nav_clear_dist": 0.25,
                "vehicle_height": ParameterValue(robot_ground_offset, value_type=float),
                "world_frame": "map",
                "map_handler/map_grid_max_length": 200.0,
                "util/terrain_free_Z": 0.25,
                "c_detector/filter_count_value": 1,
                "g_planner/goal_adjust_radius": 0.60,
                "is_attempt_autoswitch": True,
            }],
            remappings=[
                ("/odom_world", "/state_estimation"),
                ("/terrain_cloud", "/terrain_map_ext"),
                # FAR's scan handler needs the registered return/intensity
                # cloud to ray-trace dynamic objects against the terrain map;
                # feeding terrain labels here would discard that information.
                ("/scan_cloud", "/registered_scan"),
                ("/terrain_local_cloud", "/terrain_map"),
            ],
        ),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(graph_decoder_launch)),

        # The online mode has no static route-repair path.  FAR's dynamic
        # /way_point is consumed directly by localPlanner.
        GroupAction([
            SetRemap(src="/cmd_vel", dst="/cmd_vel_raw"),
            IncludeLaunchDescription(
                XMLLaunchDescriptionSource(local_planner_launch),
                launch_arguments={
                    "sensorOffsetX": sensor_offset_x,
                    "sensorOffsetY": sensor_offset_y,
                    "cameraOffsetZ": camera_offset_z,
                    "maxSpeed": max_speed,
                    "yawRateGain": yaw_rate_gain,
                    "maxYawRate": max_yaw_rate,
                    "maxYawAccel": max_yaw_accel,
                    "yawRateDeadband": yaw_rate_deadband,
                    "autonomyMode": autonomy_mode,
                    "autonomySpeed": autonomy_speed,
                    "useActivePathDirection": "false",
                    "is_real_robot": "true",
                }.items(),
            ),
        ]),
        Node(
            package="ndt_initial_localizer",
            executable="localization_command_gate",
            name="localization_command_gate",
            output="screen",
            parameters=[{
                "ready_topic": "/localization_ready",
                "cmd_vel_in": "/cmd_vel_raw",
                "cmd_vel_out": "/cmd_vel",
                "stop_topic": "/stop",
                "stop_publish_rate": 10.0,
                "gate.block_autonomous_before_localized": True,
                "gate.allow_manual_before_localized": False,
                "gate.ready_timeout": 0.75,
                "gate.status": "/localization_gate/status",
            }],
        ),

        Node(
            package="rviz2",
            executable="rviz2",
            name="far_rviz",
            output="screen",
            arguments=["-d", rviz_config],
            condition=IfCondition(start_rviz),
        ),
        # Point-LIO publishes the continuously growing map in camera_init.  An
        # identity static transform keeps the existing FAR/RViz map frame while
        # making the frame contract explicit for TF consumers.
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
