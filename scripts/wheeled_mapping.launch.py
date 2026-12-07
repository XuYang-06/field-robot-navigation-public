"""Standalone Point-LIO mapping using the deployed wheel sensor calibration."""
import importlib.util
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def mapping_nodes(root, output_path, start_rviz=True,
                  scan_topic="/registered_scan", odom_topic="/state_estimation"):
    helper = root / "src/bringup/vehicle_simulator/launch/wheeled_navigation_profile.py"
    spec = importlib.util.spec_from_file_location("wheeled_mapping_profile", helper)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    profile = module.load_wheeled_profile(os.environ.get("WHEELED_CONFIG",
        root / "src/navigation/wheeled_nav/config/wheeled_hybrid_competition.yaml"))
    lidar_config = os.environ.get("WHEELED_LIVOX_CONFIG",
        root / "src/navigation/wheeled_nav/config/MID360_wheeled_config.json")
    lio_share = Path(get_package_share_directory("point_lio_unilidar"))
    adapter = {axis: profile["mid360_" + axis]
               for axis in ("roll", "pitch", "yaw", "x", "y", "z")}
    adapter.update(module.wheeled_self_filter_parameters(profile))
    adapter["zero_linear_acceleration_for_slam"] = False
    nodes = [
        Node(package="livox_ros_driver2", executable="livox_ros_driver2_node",
             name="livox_lidar_publisher", output="screen", parameters=[{
                 "xfer_format": 0, "multi_topic": 0, "data_src": 0,
                 "publish_freq": 10.0, "output_data_type": 0,
                 "frame_id": "livox_frame", "user_config_path": str(lidar_config)}]),
        Node(package="transform_sensors", executable="livox_mid360_adapter",
             name="livox_mid360_adapter", output="screen", parameters=[adapter]),
        Node(package="point_lio_unilidar", executable="pointlio_mapping",
             name="laserMapping", output="screen", parameters=[
                 str(os.environ.get("WHEELED_LIO_CONFIG", lio_share / "config/mid360.yaml")), {
                     # The Python adapter preserves Livox acceleration in g.
                     "mapping.acc_norm": 1.0, "use_imu_as_input": False,
                     "prop_at_freq_of_imu": True, "init_map_size": 10,
                     "common.con_frame": False, "point_filter_num": 2,
                     "space_down_sample": True, "filter_size_surf": 0.10,
                     "filter_size_map": 0.10, "cube_side_length": 1000.0,
                     "pcd_save.pcd_save_en": bool(output_path), "pcd_save.interval": -1,
                     "pcd_save.file_path": output_path or "/tmp/unused_survey_lio.pcd",
                     "publish.path_en": True, "publish.scan_publish_en": True}],
             remappings=[("/cloud_registered", scan_topic),
                         ("/aft_mapped_to_init", odom_topic)]),
    ]
    if start_rviz:
        nodes.append(Node(package="rviz2", executable="rviz2", name="mapping_rviz",
                          arguments=["-d", str(lio_share / "rviz_cfg/loam_livox2.rviz")]))
    return nodes


def generate_launch_description():
    root = Path(__file__).resolve().parent.parent
    return LaunchDescription(mapping_nodes(root, os.environ["MAPPING_OUTPUT_PATH"]))
