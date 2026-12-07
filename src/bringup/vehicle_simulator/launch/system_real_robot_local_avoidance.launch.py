"""Map-free MID-360 local obstacle avoidance for the real Go2.

This is the maintained equivalent of workspace 77's ``system_real_robot``
pipeline.  It deliberately starts no NDT localizer, static/global PCD loader,
FAR global planner, graph decoder, or route-repair node.  A joystick supplies
the desired local direction while Point-LIO, terrain_analysis and localPlanner
select a collision-free short trajectory.
"""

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
    sensor_offset_x = LaunchConfiguration("sensorOffsetX")
    sensor_offset_y = LaunchConfiguration("sensorOffsetY")
    camera_offset_z = LaunchConfiguration("cameraOffsetZ")
    max_speed = LaunchConfiguration("maxSpeed")
    start_joy = LaunchConfiguration("start_joy")
    start_livox_driver = LaunchConfiguration("start_livox_driver")
    start_health_monitor = LaunchConfiguration("start_health_monitor")
    start_rviz = LaunchConfiguration("start_rviz")
    is_real_robot = LaunchConfiguration("is_real_robot")
    consider_drop = LaunchConfiguration("considerDrop")
    raw_outlier_radius = LaunchConfiguration("rawSafetyOutlierRadius")
    raw_min_neighbors = LaunchConfiguration("rawSafetyMinNeighbors")

    mid360_cloud_topic = LaunchConfiguration("mid360_cloud_topic")
    mid360_imu_topic = LaunchConfiguration("mid360_imu_topic")
    mid360_roll = LaunchConfiguration("mid360Roll")
    mid360_pitch = LaunchConfiguration("mid360Pitch")
    mid360_yaw = LaunchConfiguration("mid360Yaw")
    mid360_x = LaunchConfiguration("mid360X")
    mid360_y = LaunchConfiguration("mid360Y")
    mid360_z = LaunchConfiguration("mid360Z")

    livox_driver_launch = PathJoinSubstitution(
        [FindPackageShare("livox_ros_driver2"), "launch_ROS2", "pointcloud_MID360_launch.py"]
    )
    point_lio_config = PathJoinSubstitution(
        [FindPackageShare("point_lio_unilidar"), "config", "mid360.yaml"]
    )
    terrain_analysis_launch = PathJoinSubstitution(
        [FindPackageShare("terrain_analysis"), "launch", "terrain_analysis.launch"]
    )
    local_planner_launch = PathJoinSubstitution(
        [FindPackageShare("local_planner"), "launch", "local_planner.launch"]
    )
    health_config = PathJoinSubstitution(
        [FindPackageShare("online_mapping_navigation"), "config", "outdoor_online_mapping.yaml"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("vehicle_simulator"), "rviz", "vehicle_simulator.rviz"]
    )

    return LaunchDescription([
        SetParameter(name="use_sim_time", value=False),
        DeclareLaunchArgument("sensorOffsetX", default_value="0.22"),
        DeclareLaunchArgument("sensorOffsetY", default_value="0.0"),
        DeclareLaunchArgument("cameraOffsetZ", default_value="0.0"),
        DeclareLaunchArgument(
            "maxSpeed",
            default_value="0.30",
            description="Manual assisted-driving speed limit in m/s",
        ),
        DeclareLaunchArgument("start_joy", default_value="true"),
        DeclareLaunchArgument("start_livox_driver", default_value="true"),
        DeclareLaunchArgument("start_health_monitor", default_value="true"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument("is_real_robot", default_value="true"),
        DeclareLaunchArgument(
            "considerDrop",
            default_value="false",
            description=(
                "Negative-obstacle detection. Keep false for initial indoor testing; "
                "enable only after verifying below-ground multipath outdoors."
            ),
        ),
        DeclareLaunchArgument(
            "rawSafetyOutlierRadius",
            default_value="0.12",
            description="Radius in metres used to reject isolated raw-scan ghosts",
        ),
        DeclareLaunchArgument(
            "rawSafetyMinNeighbors",
            default_value="2",
            description="Minimum local return support; zero disables the filter",
        ),
        DeclareLaunchArgument("mid360_cloud_topic", default_value="/livox/lidar"),
        DeclareLaunchArgument("mid360_imu_topic", default_value="/livox/imu"),
        # Current calibrated sensor-to-body extrinsic.  Yaw is intentionally
        # kept at the operator-selected zero.
        DeclareLaunchArgument("mid360Roll", default_value="-0.013030358"),
        DeclareLaunchArgument("mid360Pitch", default_value="0.568011494"),
        DeclareLaunchArgument("mid360Yaw", default_value="0.0"),
        DeclareLaunchArgument("mid360X", default_value="0.0"),
        DeclareLaunchArgument("mid360Y", default_value="0.0"),
        DeclareLaunchArgument("mid360Z", default_value="0.0"),

        Node(
            package="joy",
            executable="joy_node",
            name="ps3_joy",
            output="screen",
            condition=IfCondition(start_joy),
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
        Node(
            package="online_mapping_navigation",
            executable="online_mapping_health_monitor",
            name="online_mapping_health_monitor",
            output="screen",
            condition=IfCondition(start_health_monitor),
            parameters=[health_config, {
                "status_topic": "/local_avoidance/health",
                "ready_topic": "/local_avoidance/ready",
            }],
        ),
        IncludeLaunchDescription(
            XMLLaunchDescriptionSource(terrain_analysis_launch),
            launch_arguments={
                # Workspace 77 used true here, which fills sparse/no-return
                # cells with 1.5 m virtual obstacles and looks like an obstacle
                # floating in empty air.  This mode uses real returns only.
                "noDataObstacle": "false",
                "considerDrop": consider_drop,
            }.items(),
        ),
        IncludeLaunchDescription(
            XMLLaunchDescriptionSource(local_planner_launch),
            launch_arguments={
                "sensorOffsetX": sensor_offset_x,
                "sensorOffsetY": sensor_offset_y,
                "cameraOffsetZ": camera_offset_z,
                "maxSpeed": max_speed,
                "autonomyMode": "false",
                "useActivePathDirection": "false",
                "rawSafetyOutlierRadius": raw_outlier_radius,
                "rawSafetyMinNeighbors": raw_min_neighbors,
                "is_real_robot": is_real_robot,
            }.items(),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="local_avoidance_rviz",
            output="screen",
            arguments=["-d", rviz_config],
            condition=IfCondition(start_rviz),
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="mapToCameraInitLocalAvoidance",
            arguments=["0", "0", "0", "0", "0", "0", "/map", "/camera_init"],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="aftMappedToSensorLocalAvoidance",
            arguments=["0", "0", "0", "0", "0", "0", "/aft_mapped", "/sensor"],
        ),
    ])
