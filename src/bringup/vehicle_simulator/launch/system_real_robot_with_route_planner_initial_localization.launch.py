import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def flatten_ros_parameters(parameters, prefix=""):
    """把嵌套 YAML 转成唯一的点号参数名，避免 Foxy 的节点级 YAML 压过真机覆盖值。"""
    flattened = {}
    for name, value in parameters.items():
        full_name = f"{prefix}.{name}" if prefix else name
        if isinstance(value, dict):
            flattened.update(flatten_ros_parameters(value, full_name))
        else:
            flattened[full_name] = value
    return flattened


def generate_launch_description():
    default_map_path = os.environ.get(
        "GO2_MAP_PATH",
        str(next((parent for parent in Path(__file__).resolve().parents
                  if (parent / "maps").is_dir() and (parent / "scripts").is_dir()),
                 Path(os.environ.get("GO2_PROJECT_ROOT", os.getcwd()))) /
            "maps" / "clean_with_route.pcd"),
    )
    sensor_offset_x = LaunchConfiguration("sensorOffsetX")
    sensor_offset_y = LaunchConfiguration("sensorOffsetY")
    camera_offset_z = LaunchConfiguration("cameraOffsetZ")
    vehicle_x = LaunchConfiguration("vehicleX")
    vehicle_y = LaunchConfiguration("vehicleY")
    max_speed = LaunchConfiguration("maxSpeed")
    yaw_rate_gain = LaunchConfiguration("yawRateGain")
    max_yaw_rate = LaunchConfiguration("maxYawRate")
    max_yaw_accel = LaunchConfiguration("maxYawAccel")
    yaw_rate_deadband = LaunchConfiguration("yawRateDeadband")
    autonomy_mode = LaunchConfiguration("autonomyMode")
    autonomy_speed = LaunchConfiguration("autonomySpeed")
    robot_ground_offset = LaunchConfiguration("robotGroundOffset")
    check_terrain_conn = LaunchConfiguration("checkTerrainConn")
    pcd_path = LaunchConfiguration("pcd_path")
    localization_config = LaunchConfiguration("localization_config")
    enable_gicp_refinement = LaunchConfiguration("enable_gicp_refinement")
    enable_periodic_check = LaunchConfiguration("enable_periodic_check")
    start_rviz = LaunchConfiguration("start_rviz")
    start_livox_driver = LaunchConfiguration("start_livox_driver")
    start_hikvision_aruco = LaunchConfiguration("start_hikvision_aruco")
    enable_aruco_initialization = LaunchConfiguration("enable_aruco_initialization")
    go2_network_interface = LaunchConfiguration("go2_network_interface")
    aruco_dictionary = LaunchConfiguration("aruco_dictionary")
    aruco_marker_size = LaunchConfiguration("aruco_marker_size")
    aruco_initial_pose_config = LaunchConfiguration("aruco_initial_pose_config")
    mid360_cloud_topic = LaunchConfiguration("mid360_cloud_topic")
    mid360_imu_topic = LaunchConfiguration("mid360_imu_topic")
    mid360_roll = LaunchConfiguration("mid360Roll")
    mid360_pitch = LaunchConfiguration("mid360Pitch")
    mid360_yaw = LaunchConfiguration("mid360Yaw")
    mid360_x = LaunchConfiguration("mid360X")
    mid360_y = LaunchConfiguration("mid360Y")
    mid360_z = LaunchConfiguration("mid360Z")

    point_lio_share = FindPackageShare("point_lio_unilidar")
    localizer_share = FindPackageShare("ndt_initial_localizer")

    local_planner_launch = PathJoinSubstitution([FindPackageShare("local_planner"), "launch", "local_planner.launch"])
    terrain_analysis_launch = PathJoinSubstitution([FindPackageShare("terrain_analysis"), "launch", "terrain_analysis.launch"])
    terrain_analysis_ext_launch = PathJoinSubstitution([FindPackageShare("terrain_analysis_ext"), "launch", "terrain_analysis_ext.launch"])
    graph_decoder_launch = PathJoinSubstitution([FindPackageShare("graph_decoder"), "launch", "decoder.launch"])
    livox_driver_launch = PathJoinSubstitution(
        [FindPackageShare("livox_ros_driver2"), "launch_ROS2", "pointcloud_MID360_launch.py"]
    )
    hikvision_aruco_launch = PathJoinSubstitution(
        [FindPackageShare("go2_camera_bridge"), "launch", "hikvision_aruco.launch.py"]
    )

    route_planner_config = PathJoinSubstitution([FindPackageShare("far_planner"), "config", "default.yaml"])
    terrain_adapter_config = os.path.join(
        get_package_share_directory("far_pcd_terrain_adapter"),
        "config",
        "far_pcd_terrain_adapter.yaml",
    )
    local_route_repair_config = os.path.join(
        get_package_share_directory("local_route_repair"),
        "config",
        "local_route_repair.yaml",
    )
    rviz_config = PathJoinSubstitution([localizer_share, "config", "ndt_initial_localizer.rviz"])
    point_lio_config = PathJoinSubstitution([point_lio_share, "config", "mid360.yaml"])

    # ROS 2 Foxy 中，节点专属 YAML 会压过后续 /** 通配参数文件。若直接把配置
    # 文件和 {"map.pcd_path": pcd_path} 分两项传入，适配器最终仍会读到 YAML
    # 中的空路径并报 MAP_LOAD_FAILED。先读取节点参数，再在同一字典中合并真机
    # 地图覆盖值，确保 NDT 与全局规划器实际使用同一份 PCD。
    with open(terrain_adapter_config, "r", encoding="utf-8") as config_file:
        terrain_adapter_yaml = yaml.safe_load(config_file)
    terrain_adapter_params = dict(
        terrain_adapter_yaml.get("far_pcd_terrain_adapter", {}).get(
            "ros__parameters", {}
        )
    )
    terrain_adapter_params.update(
        {
            "map.pcd_path": pcd_path,
            # NDT 已发布背景地图，真机避免再发送一份大型 PCD。
            "map.publish_full_map": False,
            # /state_estimation 是 MID360 位姿；全局到达判断必须先换算到与
            # localPlanner/pathFollower 相同的机器狗机身中心。
            "layer_tracking.sensor_offset_x": sensor_offset_x,
            "layer_tracking.sensor_offset_y": sensor_offset_y,
            # /state_estimation 的 Z 是 Point-LIO camera_init 原点，不是旧配置
            # 假设的 0.62 m 机身顶点。当前点云地面平面拟合得到 Point-LIO/雷达
            # 参考原点距地约 0.50 m；同时放宽向下搜索窗口以覆盖站姿轻微变化。
            "layer_tracking.robot_ground_offset": ParameterValue(
                robot_ground_offset, value_type=float
            ),
            "layer_tracking.search_below_min": 0.10,
            "layer_tracking.search_below_max": 0.50,
            # /way_point 只允许局部路线修复器发布，避免静态短前视点与动态绕障
            # 前视点互相覆盖。
            "global_route.publish_guide_waypoint": False,
        }
    )

    with open(local_route_repair_config, "r", encoding="utf-8") as config_file:
        local_route_repair_yaml = yaml.safe_load(config_file)
    local_route_repair_params = flatten_ros_parameters(
        local_route_repair_yaml.get("local_route_repair", {}).get("ros__parameters", {})
    )
    local_route_repair_params.update(
        {
            "topics.global_path": "/far_pcd_terrain_adapter/global_guide_path",
            "topics.odometry": "/state_estimation",
            "topics.obstacle_cloud": "/terrain_map",
            "topics.tracking_waypoint": "/way_point",
            "tracking.enabled": True,
            "tracking.sensor_offset_x": sensor_offset_x,
            "tracking.sensor_offset_y": sensor_offset_y,
        }
    )

    return LaunchDescription([
        SetParameter(name="use_sim_time", value=False),
        DeclareLaunchArgument("sensorOffsetX", default_value="0.22"),
        DeclareLaunchArgument("sensorOffsetY", default_value="0.0"),
        DeclareLaunchArgument("cameraOffsetZ", default_value="0.0"),
        DeclareLaunchArgument("vehicleX", default_value="0.0"),
        DeclareLaunchArgument("vehicleY", default_value="0.0"),
        DeclareLaunchArgument(
            "maxSpeed",
            default_value="0.5",
            description="真机局部路径跟随最大速度，单位 m/s",
        ),
        DeclareLaunchArgument(
            "yawRateGain",
            default_value="1.25",
            description="真机自主转向比例增益；提高响应但不改变碰撞检查",
        ),
        DeclareLaunchArgument(
            "maxYawRate",
            default_value="60.0",
            description="真机自主转向最大角速度，单位 deg/s",
        ),
        DeclareLaunchArgument(
            "maxYawAccel",
            default_value="240.0",
            description="真机自主转向最大角加速度，单位 deg/s^2",
        ),
        DeclareLaunchArgument(
            "yawRateDeadband",
            default_value="2.0",
            description="小于该角度的路线误差不反复修正，单位 deg",
        ),
        DeclareLaunchArgument(
            "autonomyMode",
            default_value="true",
            description="接收分层全局规划器短前视点后启用局部自主跟随",
        ),
        DeclareLaunchArgument(
            "autonomySpeed",
            default_value="0.5",
            description="自主导航目标速度，单位 m/s",
        ),
        DeclareLaunchArgument(
            "robotGroundOffset",
            default_value="0.50",
            description="Point-LIO 里程计参考原点到地面的高度，单位 m",
        ),
        DeclareLaunchArgument("checkTerrainConn", default_value="true"),
        DeclareLaunchArgument(
            "pcd_path",
            # NDT 定位与全局规划必须读取同一份地图，防止坐标或清理结果不一致。
            # 仍可在启动时使用 pcd_path:=/其他绝对路径临时覆盖。
            default_value=default_map_path,
            description="NDT 定位与分层全局规划共同读取的静态 PCD 绝对路径",
        ),
        DeclareLaunchArgument(
            "localization_config",
            default_value=PathJoinSubstitution([localizer_share, "config", "ndt_initial_localizer.yaml"]),
        ),
        DeclareLaunchArgument("enable_gicp_refinement", default_value="false"),
        DeclareLaunchArgument("enable_periodic_check", default_value="false"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument("start_livox_driver", default_value="true"),
        DeclareLaunchArgument(
            "start_hikvision_aruco",
            default_value="true",
            description="Start the Hikvision MVS camera and ArUco detector",
        ),
        DeclareLaunchArgument(
            "enable_aruco_initialization",
            default_value="true",
            description="Convert configured ArUco landmarks to /initialpose",
        ),
        DeclareLaunchArgument(
            "go2_network_interface",
            default_value="enp42s0",
            description="Legacy ignored camera argument; Hikvision uses MVS USB",
        ),
        DeclareLaunchArgument(
            "aruco_dictionary",
            default_value="DICT_4X4_50",
        ),
        DeclareLaunchArgument(
            "aruco_marker_size",
            default_value="0.033",
            description="Black outer-edge marker size in metres",
        ),
        DeclareLaunchArgument(
            "aruco_initial_pose_config",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("go2_camera_bridge"),
                    "config",
                    "aruco_initial_pose.yaml",
                ]
            ),
        ),
        DeclareLaunchArgument("mid360_cloud_topic", default_value="/livox/lidar"),
        DeclareLaunchArgument("mid360_imu_topic", default_value="/livox/imu"),
        # MID-360 sensor-to-dog-body extrinsic: radians and metres.
        # Recalibrated on 2026-08-31 from 1200 stationary IMU samples and a
        # floor-plane point-cloud check after the sensor mount was moved.
        # Yaw intentionally remains unchanged at the operator-selected zero.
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
            parameters=[{"dev": "/dev/input/js0", "deadzone": 0.12, "autorepeat_rate": 0.0}],
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(livox_driver_launch),
            condition=IfCondition(start_livox_driver),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(hikvision_aruco_launch),
            condition=IfCondition(start_hikvision_aruco),
            launch_arguments={
                "dictionary": aruco_dictionary,
                "marker_size": aruco_marker_size,
            }.items(),
        ),

        Node(
            package="go2_camera_bridge",
            executable="aruco_initial_pose",
            name="aruco_initial_pose",
            output="screen",
            condition=IfCondition(enable_aruco_initialization),
            parameters=[aruco_initial_pose_config],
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
                    # Point-LIO needs the actual, extrinsic-rotated MID-360
                    # accelerometer samples for translational propagation.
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
                # Point-LIO 的历史轨迹不能与 localPlanner 的可执行局部路径共用
                # /path。即使当前 publish.path_en=false，保留同名发布者也会让
                # pathFollower 在以后打开轨迹显示时错误追踪 SLAM 历史轨迹。
                ("/path", "/point_lio/path"),
            ],
        ),

        Node(
            package="ndt_initial_localizer",
            executable="initial_localizer_node",
            name="ndt_initial_localizer",
            output="screen",
            parameters=[
                localization_config,
                {
                    "map.pcd_path": pcd_path,
                    # 旧 XY 地形分类器已由分层适配器替代，关闭可避免重复计算和误导调参。
                    "planner_map.enabled": False,
                    "registration.enable_gicp_refinement": ParameterValue(enable_gicp_refinement, value_type=bool),
                    "gicp.enabled": ParameterValue(enable_gicp_refinement, value_type=bool),
                    "periodic_check.enabled": ParameterValue(enable_periodic_check, value_type=bool),
                },
            ],
        ),

        Node(
            package="ndt_initial_localizer",
            executable="localization_command_gate",
            name="localization_command_gate",
            output="screen",
            parameters=[localization_config],
        ),

        Node(
            package="ndt_initial_localizer",
            executable="navigation_chain_monitor",
            name="navigation_chain_monitor",
            output="screen",
            parameters=[localization_config],
        ),

        GroupAction([
            SetRemap(src="/cmd_vel", dst="/cmd_vel_raw"),
            IncludeLaunchDescription(
                XMLLaunchDescriptionSource(local_planner_launch),
                launch_arguments={
                    "sensorOffsetX": sensor_offset_x,
                    "sensorOffsetY": sensor_offset_y,
                    "cameraOffsetZ": camera_offset_z,
                    "goalX": vehicle_x,
                    "goalY": vehicle_y,
                    "maxSpeed": max_speed,
                    "yawRateGain": yaw_rate_gain,
                    "maxYawRate": max_yaw_rate,
                    "maxYawAccel": max_yaw_accel,
                    "yawRateDeadband": yaw_rate_deadband,
                    "autonomyMode": autonomy_mode,
                    "autonomySpeed": autonomy_speed,
                    "is_real_robot": "true",
                }.items(),
            ),
        ]),

        IncludeLaunchDescription(XMLLaunchDescriptionSource(terrain_analysis_launch)),
        IncludeLaunchDescription(
            XMLLaunchDescriptionSource(terrain_analysis_ext_launch),
            launch_arguments={"checkTerrainConn": check_terrain_conn}.items(),
        ),

        # 分层全局规划入口：同一 XY 保留多个 Z 楼面，以完整静态 PCD 为底图；
        # /terrain_map 中无法与静态三维回波匹配的新障碍进入带寿命的增量覆盖层，
        # 阻断当前路线时对原 Goalpoint 重新运行全局 A*。/goal_point 留给 FAR 对照诊断。
        Node(
            package="far_pcd_terrain_adapter",
            executable="far_pcd_terrain_adapter_node",
            name="far_pcd_terrain_adapter",
            output="screen",
            parameters=[terrain_adapter_params],
        ),

        # 局部路线修复是静态全局线与 MID360 实时障碍之间的融合层。发现全局线被
        # 新障碍阻断时先用局部 A* 绕到障碍后方并回归，再把活动路线的长前视点
        # 交给原版 localPlanner 做轨迹库碰撞检查。
        Node(
            package="local_route_repair",
            executable="local_route_repair_node",
            name="local_route_repair",
            output="screen",
            parameters=[local_route_repair_params],
        ),

        Node(
            package="far_planner",
            executable="far_planner",
            name="far_planner",
            output="screen",
            parameters=[
                route_planner_config,
                {
                    # FAR 保留每个阶段的轮廓、可见图与状态诊断；静态完整路线由
                    # far_pcd_terrain_adapter 提供，实时碰撞由 local_planner 负责。
                    "main_run_freq": 2.5,
                    "is_static_env": False,
                    "input_voxel_filter_enabled": True,
                    "robot_dim": 0.45,
                    # FAR 也必须使用与分层地形适配器相同的里程计原点离地高度，
                    # 否则会把当前地面和目标地面投影到错误的 Z 层。
                    "vehicle_height": ParameterValue(robot_ground_offset, value_type=float),
                    "util/terrain_free_Z": 0.25,
                    "c_detector/filter_count_value": 1,
                    "g_planner/goal_adjust_radius": 0.60,
                },
            ],
            remappings=[
                ("/odom_world", "/state_estimation"),
                ("/terrain_cloud", "/far_pcd_terrain_adapter/terrain_cloud"),
                # 实时 terrain_analysis 输出的 intensity 是相对地面高度，可供 FAR
                # 按 util/terrain_free_Z 分类。绝不能把 /registered_scan（反射强度）
                # 接到 terrain_local_cloud，否则大约 98% 的雷达点会被误判为障碍。
                ("/scan_cloud", "/terrain_map"),
                ("/terrain_local_cloud", "/terrain_map"),
                # 真机 /way_point 由全局指示线适配器直接交给 local_planner；FAR
                # 的局部可见图航点仅保留诊断，避免 goal_edges=0 阻断全局路线。
                ("/way_point", "/far_planner/way_point_debug"),
            ],
        ),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(graph_decoder_launch)),

        Node(
            package="rviz2",
            executable="rviz2",
            name="far_rviz",
            arguments=["-d", rviz_config],
            # Goalpoint 先进入安全全局规划入口；适配器验证后才发布 FAR 阶段目标。
            remappings=[("/goal_point", "/far_pcd_terrain_adapter/raw_goal")],
            condition=IfCondition(start_rviz),
        ),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="loamInterfaceTransPubVehicle",
            arguments=["0", "0", "0", "0", "0", "0", "/aft_mapped", "/sensor"],
        ),
    ])
