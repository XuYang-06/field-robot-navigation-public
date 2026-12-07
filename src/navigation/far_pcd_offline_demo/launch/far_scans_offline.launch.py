from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os
from pathlib import Path
import yaml


def generate_launch_description():
    default_map_path = os.environ.get(
        "GO2_MAP_PATH",
        str(next((parent for parent in Path(__file__).resolve().parents
                  if (parent / "maps").is_dir() and (parent / "scripts").is_dir()),
                 Path(os.environ.get("GO2_PROJECT_ROOT", os.getcwd()))) /
            "maps" / "clean_with_route.pcd"),
    )
    demo_share = get_package_share_directory("far_pcd_offline_demo")
    far_config = os.path.join(demo_share, "config", "far_scans_offline.yaml")
    rviz_config = os.path.join(demo_share, "config", "far_scans_offline.rviz")

    pcd_path = LaunchConfiguration("pcd_path")
    start_x = LaunchConfiguration("start_x")
    start_y = LaunchConfiguration("start_y")
    start_z = LaunchConfiguration("start_z")
    start_yaw_deg = LaunchConfiguration("start_yaw_deg")
    start_rviz = LaunchConfiguration("start_rviz")
    auto_move = LaunchConfiguration("auto_move")
    simulation_speed = LaunchConfiguration("simulation_speed")
    body_clearance_radius = LaunchConfiguration("body_clearance_radius")
    preferred_clearance_radius = LaunchConfiguration("preferred_clearance_radius")
    far_nav_clear_dist = LaunchConfiguration("far_nav_clear_dist")

    # 单独提取虚拟机器狗参数并合并 launch 覆盖项，避免 ROS 2 Foxy 中节点专属
    # YAML 参数优先于后续通配参数文件，导致 simulation_speed 覆盖不生效。
    with open(far_config, "r", encoding="utf-8") as config_file:
        all_params = yaml.safe_load(config_file)
    pose_params = dict(
        all_params.get("far_offline_pose_source", {}).get("ros__parameters", {})
    )
    adapter_params = dict(
        all_params.get("far_pcd_terrain_adapter", {}).get("ros__parameters", {})
    )
    far_params = dict(
        all_params.get("far_planner", {}).get("ros__parameters", {})
    )
    default_auto_move = "true" if pose_params.get("auto_move", True) else "false"
    default_simulation_speed = str(pose_params.get("linear_speed_mps", 0.60))
    pose_params.update({
        "x": start_x,
        "y": start_y,
        "z": start_z,
        "yaw_deg": start_yaw_deg,
        "auto_move": ParameterValue(auto_move, value_type=bool),
        "linear_speed_mps": ParameterValue(simulation_speed, value_type=float),
    })
    adapter_params.update({
        "map.pcd_path": pcd_path,
        "global_route.body_clearance_radius": ParameterValue(
            body_clearance_radius, value_type=float
        ),
        "global_route.preferred_clearance_radius": ParameterValue(
            preferred_clearance_radius, value_type=float
        ),
    })
    far_params.update({
        "util/nav_clear_dist": ParameterValue(far_nav_clear_dist, value_type=float),
    })

    return LaunchDescription([
        DeclareLaunchArgument(
            "pcd_path",
            default_value=default_map_path,
            description="用于离线全局规划的带通行路线 PCD 地图",
        ),
        DeclareLaunchArgument("start_x", default_value="-17.04"),
        DeclareLaunchArgument("start_y", default_value="-6.39"),
        DeclareLaunchArgument("start_z", default_value="-0.19"),
        DeclareLaunchArgument("start_yaw_deg", default_value="-168.0"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument(
            "auto_move",
            default_value=default_auto_move,
            description="是否让虚拟机器狗自动跟随静态 A* 短前视点",
        ),
        DeclareLaunchArgument(
            "simulation_speed",
            default_value=default_simulation_speed,
            description="虚拟机器狗平面移动速度，单位 m/s",
        ),
        DeclareLaunchArgument(
            "body_clearance_radius",
            default_value="0.10",
            description="静态 A* 硬净空，clean_with_route.pcd 默认一格 0.10 m",
        ),
        DeclareLaunchArgument(
            "preferred_clearance_radius",
            default_value="0.325",
            description="静态 A* 的软优选净空半径，单位 m",
        ),
        DeclareLaunchArgument(
            "far_nav_clear_dist",
            default_value="0.15",
            description="FAR 可见图诊断使用的连边净空，单位 m",
        ),

        # 独立分层适配器直接读取 clean_with_route.pcd：同一 XY 保留多个楼面，只输出机器人
        # 当前可连通地表及其相对高度障碍，不再经过 NDT 节点的平面 XY 分类器。
        Node(
            package="far_pcd_terrain_adapter",
            executable="far_pcd_terrain_adapter_node",
            name="far_pcd_terrain_adapter",
            output="screen",
            # Foxy 中节点专属 YAML 的优先级高于后续 /** 通配参数。必须先读出
            # 本节点参数再合并 launch 覆盖值，否则命令行看似设置成功、节点实际
            # 仍使用 YAML 旧值。
            parameters=[adapter_params],
        ),

        # 虚拟机器狗发布里程计，并根据适配器输出的静态 A* 短前视点逐步移动。
        Node(
            package="far_pcd_offline_demo",
            executable="offline_pose_source",
            output="screen",
            parameters=[pose_params],
        ),

        # FAR 使用动态/增量模式。适配器先按 8 m 输出当前层连通地表，FAR 再按自身
        # 7.5 m terrain_range 处理轮廓；同一份分类点云也用于局部碰撞检查。
        # 真实雷达扫描仍保持隔离。
        Node(
            package="far_planner",
            executable="far_planner",
            name="far_planner",
            output="screen",
            parameters=[far_params],
            remappings=[
                ("/odom_world", "/state_estimation"),
                ("/terrain_cloud", "/far_pcd_terrain_adapter/terrain_cloud"),
                ("/scan_cloud", "/far_offline/unused_scan"),
                (
                    "/terrain_local_cloud",
                    "/far_pcd_terrain_adapter/terrain_local_cloud",
                ),
                # 离线运动器跟随适配器发布的全局指示线短前视点；FAR 航点只保留
                # 为诊断，避免其局部可见图 goal_edges=0 再次卡住静态路线。
                ("/way_point", "/far_offline/far_way_point_debug"),
                ("/navigation_boundary", "/far_offline/navigation_boundary"),
            ],
        ),

        Node(
            package="rviz2",
            executable="rviz2",
            name="far_scans_offline_rviz",
            arguments=["-d", rviz_config],
            output="screen",
            # Goalpoint 插件内部固定发布 /goal_point；先重映射到适配器原始目标，
            # 由适配器按目标 XY 的候选地面修正 Z 后再发布真正的 /goal_point。
            remappings=[
                ("/goal_point", "/far_pcd_terrain_adapter/raw_goal"),
            ],
            condition=IfCondition(start_rviz),
        ),
    ])
