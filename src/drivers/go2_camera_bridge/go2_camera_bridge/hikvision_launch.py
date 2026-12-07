"""Shared launch implementation; historical Go2 entry now uses Hikvision only."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('go2_camera_bridge')
    defaults = dict(start_camera_bridge='true',
        camera_parameters=os.path.join(share, 'config', 'hikvision_camera.yaml'),
        image_topic='/hikvision_camera/image_raw', camera_info_topic='/hikvision_camera/camera_info',
        frame_id='hikvision_camera_optical_frame', publish_rate='25.0',
        output_width='540', output_height='720', dictionary='DICT_4X4_50', marker_size='0.033',
        marker_sizes_by_id_json='{}', require_known_marker_size='false',
        publish_debug_image='true', publish_tf='true', tf_prefix='workpiece_aruco_',
        start_field_detector='true', field_parameters=os.path.join(share, 'config', 'field_aruco.yaml'))
    values = {key: LaunchConfiguration(key) for key in defaults}
    arguments = [DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()]
    common = {key: ParameterValue(values[key], value_type=str)
              for key in ('image_topic', 'camera_info_topic')}
    camera = Node(package='go2_camera_bridge', executable='hikvision_camera_bridge',
        name='hikvision_camera_bridge', output='screen', condition=IfCondition(values['start_camera_bridge']),
        parameters=[values['camera_parameters'], dict(common,
            frame_id=ParameterValue(values['frame_id'], value_type=str),
            publish_rate=ParameterValue(values['publish_rate'], value_type=float),
            output_width=ParameterValue(values['output_width'], value_type=int),
            output_height=ParameterValue(values['output_height'], value_type=int))])
    detector = Node(package='go2_camera_bridge', executable='aruco_detector', name='aruco_detector',
        namespace='aruco', output='screen', parameters=[dict(common,
            dictionary=ParameterValue(values['dictionary'], value_type=str),
            marker_size=ParameterValue(values['marker_size'], value_type=float),
            marker_sizes_by_id_json=ParameterValue(values['marker_sizes_by_id_json'], value_type=str),
            require_known_marker_size=ParameterValue(values['require_known_marker_size'], value_type=bool),
            publish_debug_image=ParameterValue(values['publish_debug_image'], value_type=bool),
            publish_tf=ParameterValue(values['publish_tf'], value_type=bool),
            tf_prefix=ParameterValue(values['tf_prefix'], value_type=str))])
    field = Node(package='go2_camera_bridge', executable='aruco_detector', name='field_aruco_detector',
        namespace='field_aruco', output='screen', condition=IfCondition(values['start_field_detector']),
        parameters=[values['field_parameters'], common])
    exits = [RegisterEventHandler(OnProcessExit(target_action=node,
             on_exit=[Shutdown(reason='海康相机/ArUco子进程退出')])) for node in (camera, detector, field)]
    return LaunchDescription(arguments + exits + [camera, detector, field])
