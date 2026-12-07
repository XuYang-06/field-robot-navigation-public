"""FAST-LIO2 mapping launch using the deployed wheel sensor calibration.

Parallel to wheeled_mapping.launch.py (Point-LIO) but uses FAST-LIO2 backend.
Preserves the same /state_estimation and /registered_scan topic contract.
"""
import importlib.util
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def mapping_nodes(root, output_path, start_rviz=True,
                  scan_topic="/registered_scan", odom_topic="/state_estimation"):
    """Build FAST-LIO2 mapping nodes with proper MID360 adapter chain."""
    helper = root / "src/bringup/vehicle_simulator/launch/wheeled_navigation_profile.py"
    spec = importlib.util.spec_from_file_location("wheeled_mapping_profile", helper)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    profile = module.load_wheeled_profile(os.environ.get("WHEELED_CONFIG",
        root / "src/navigation/wheeled_nav/config/wheeled_hybrid_competition.yaml"))

    lidar_config = os.environ.get("WHEELED_LIVOX_CONFIG",
        root / "src/navigation/wheeled_nav/config/MID360_wheeled_config.json")

    # MID360 adapter parameters from chassis profile
    adapter = {axis: profile["mid360_" + axis]
               for axis in ("roll", "pitch", "yaw", "x", "y", "z")}
    adapter.update(module.wheeled_self_filter_parameters(profile))
    adapter["zero_linear_acceleration_for_slam"] = False

    # FAST-LIO2 config
    fast_lio_config = os.environ.get("WHEELED_LIO_CONFIG", "")
    if not fast_lio_config:
        # Try to find FAST-LIO config
        candidates = [
            root / "src/fast_lio/config/mid360.yaml",
            root / "src/FAST_LIO/config/mid360.yaml",
        ]
        for c in candidates:
            if c.is_file():
                fast_lio_config = str(c)
                break
    if not fast_lio_config:
        raise RuntimeError(
            "FAST-LIO2 config not found. Set WHEELED_LIO_CONFIG or install fast_lio package."
        )

    nodes = [
        # Livox MID360 driver
        Node(package="livox_ros_driver2", executable="livox_ros_driver2_node",
             name="livox_lidar_publisher", output="screen", parameters=[{
                 "xfer_format": 0, "multi_topic": 0, "data_src": 0,
                 "publish_freq": 10.0, "output_data_type": 0,
                 "frame_id": "livox_frame", "user_config_path": str(lidar_config)}]),
        # MID360 coordinate adapter
        Node(package="transform_sensors", executable="livox_mid360_adapter",
             name="livox_mid360_adapter", output="screen", parameters=[adapter]),
        # FAST-LIO2 mapping
        # NOTE: FAST-LIO uses different parameter conventions from Point-LIO:
        # - Odometry output topic is typically /Odometry (remapped to /state_estimation)
        # - acc_norm handling differs; verify with actual FAST-LIO2 ROS2 build
        # - lidar_type and preprocess params need separate verification
        Node(package="fast_lio", executable="fastlio_mapping",
             name="laserMapping", output="screen", parameters=[
                 fast_lio_config, {
                     "use_imu_as_input": False,
                     "prop_at_freq_of_imu": True,
                     "point_filter_num": 2,
                     "space_down_sample": True,
                     "filter_size_surf": 0.10,
                     "filter_size_map": 0.10,
                     "cube_side_length": 1000.0,
                     "pcd_save.pcd_save_en": bool(output_path),
                     "pcd_save.interval": -1,
                     "pcd_save.file_path": output_path or "/tmp/unused_fastlio.pcd",
                     "publish.path_en": True,
                     "publish.scan_publish_en": True,
                 }],
             remappings=[
                 ("/cloud_registered", scan_topic),
                 ("/Odometry", odom_topic),
             ]),
    ]
    if start_rviz:
        rviz_config = root / "src/fast_lio/rviz_cfg/fastlio.rviz"
        if not rviz_config.is_file():
            # Fallback to Point-LIO rviz config
            try:
                lio_share = Path(get_package_share_directory("point_lio_unilidar"))
                rviz_config = lio_share / "rviz_cfg/loam_livox2.rviz"
            except Exception:
                pass
        if rviz_config.is_file():
            nodes.append(Node(package="rviz2", executable="rviz2", name="mapping_rviz",
                              arguments=["-d", str(rviz_config)]))
    return nodes


def generate_launch_description():
    root = Path(__file__).resolve().parent.parent
    return LaunchDescription(mapping_nodes(root, os.environ["MAPPING_OUTPUT_PATH"]))
