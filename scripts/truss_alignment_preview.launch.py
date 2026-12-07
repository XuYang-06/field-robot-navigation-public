"""Start camera, existing ArUco detector, and parking-pose preview."""
from pathlib import Path
import os
import yaml
from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).resolve().parent.parent
    config = Path(os.environ.get('TRUSS_ALIGNMENT_CONFIG',root/'src/navigation/wheeled_nav/config/truss_alignment.yaml'))
    c = yaml.safe_load(config.read_text())
    nodes = [
        Node(package='go2_camera_bridge', executable='d435_camera', output='screen',
             parameters=[{'calibration':str(Path(os.environ.get('FAST_CALIB_CONFIG',root/'calibration/fast_calib'))/'camera.yaml'),
                          'frame_rate':float(os.environ.get('FAST_CALIB_CAMERA_FPS','8')),
                          **({'device':os.environ['FAST_CALIB_CAMERA_DEVICE']} if os.environ.get('FAST_CALIB_CAMERA_DEVICE') else {})}]),
        Node(package='go2_camera_bridge', executable='aruco_detector', output='screen',
             parameters=[{'dictionary':c['dictionary'], 'marker_size':c['marker_size'],
                'image_topic':'/truss/camera/image_raw', 'camera_info_topic':'/truss/camera/camera_info',
                'detections_topic':'/truss/detections', 'poses_topic':'/truss/marker_poses',
                'debug_image_topic':'/truss/debug_image', 'publish_tf':False}]),
        Node(package='wheeled_nav', executable='truss_alignment_preview', output='screen',
             parameters=[{'config_path':str(config)}]),
    ]
    handlers = [RegisterEventHandler(OnProcessExit(target_action=n,
        on_exit=[EmitEvent(event=Shutdown(reason='Truss preview component exited'))])) for n in nodes]
    return LaunchDescription([SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',
        str(root/'scripts/fastdds_large_data.xml'))]+handlers+nodes)
