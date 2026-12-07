from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration("config")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("local_route_repair"), "config", "local_route_repair.yaml"]
                ),
                description="局部路线修复插件的参数文件",
            ),
            Node(
                package="local_route_repair",
                executable="local_route_repair_node",
                name="local_route_repair",
                output="screen",
                parameters=[config],
            ),
        ]
    )
