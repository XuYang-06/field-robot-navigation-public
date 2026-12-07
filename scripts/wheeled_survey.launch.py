"""Task-one autonomous mapping; reuse the wheel lidar, A* and USB chain."""
import importlib.util
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load(path, name):
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


def launch_nodes(context):
    root=Path(__file__).resolve().parent.parent
    config_path=Path(LaunchConfiguration('config').perform(context)).expanduser().resolve()
    output=Path(LaunchConfiguration('output_directory').perform(context)).expanduser().resolve()
    core=load(root/'src/navigation/wheeled_survey/scripts/survey_core.py','survey_launch_core')
    with config_path.open() as f:
        config=core.validate_config(yaml.safe_load(f))
    profile_module=load(root/'src/bringup/vehicle_simulator/launch/wheeled_navigation_profile.py','survey_profile')
    motion=profile_module.parse_bool(LaunchConfiguration('enable_motion').perform(context),'enable_motion')
    rviz=profile_module.parse_bool(LaunchConfiguration('start_rviz').perform(context),'start_rviz')
    sensors=profile_module.parse_bool(LaunchConfiguration('start_sensors').perform(context),'start_sensors')
    if motion and not sensors:
        raise ValueError('motion requires live sensors')
    profile=profile_module.load_wheeled_profile(os.environ.get('WHEELED_CONFIG',root/'src/navigation/wheeled_nav/config/wheeled_hybrid_competition.yaml'),motion,not motion)
    if output.exists():
        raise ValueError('use a new output_directory; existing maps are never overwritten: '+str(output))
    output.mkdir(parents=True)
    common={'sensor_offset_x':float(profile['sensor_offset_x']),'sensor_offset_y':float(profile['sensor_offset_y'])}
    mapping=load(root/'scripts/wheeled_mapping.launch.py','survey_lio')
    online=Path(get_package_share_directory('online_mapping_navigation'))/'config/outdoor_online_mapping.yaml'
    nodes=mapping.mapping_nodes(root,None,False,'/survey/scan_local','/survey/odom_local') if sensors else []
    nodes += [
        Node(package='wheeled_survey',executable='survey_node.py',name='task1_survey',output='screen',
             prefix=['/usr/bin/python3'],parameters=[common,{'config_path':str(config_path),
             'output_directory':str(output),'sensor_height':float(profile['robot_ground_offset'])}]),
        Node(package='online_mapping_navigation',executable='online_mapping_health_monitor',
             name='online_mapping_health_monitor',output='screen',parameters=[str(online)]),
        Node(package='online_mapping_navigation',executable='online_map_recorder',name='online_map_recorder',
             output='screen',parameters=[str(online),{'output_file':str(output/'map.pcd'),'voxel_size':.10}]),
        # The incoming cloud is an authoritative ONLINE terrain snapshot. The
        # legacy flag only disables the separate old-PCD/raw visibility merger.
        Node(package='wheeled_hybrid_nav',executable='hybrid_planner',name='hybrid_planner',output='screen',
             parameters=[common,{'planning_algorithm':'astar2d','static_map_only':True,
             'resolution':float(config['terrain']['resolution']),'support_fill_radius':0.0,
             'negative_support_radius':float(config['terrain']['support_radius']),
             'planning_radius':float(profile['planning_radius']),'allow_reverse':False,
             'allow_spin_in_place':True,'soft_cost_distance':.20,'obstacle_max_height':2.0}],
             remappings=[('/far_pcd_terrain_adapter/terrain_cloud','/survey/terrain')]),
        Node(package='wheeled_hybrid_nav',executable='hybrid_follower.py',name='hybrid_follower',output='screen',
             prefix=['/usr/bin/python3'],parameters=[common,{
             'max_speed':float(profile['max_speed']),'max_yaw_rate':float(profile['max_yaw_rate']),
             'max_acceleration':float(profile['max_linear_acceleration']),
             'max_yaw_acceleration':float(profile['max_yaw_acceleration']),
             'lookahead':.25,'minimum_lookahead':.06,'min_spin_command_yaw_rate':.15,
             'max_spin_yaw_rate':.45,'min_spin_hold_time':.20,
             'measured_yaw_ratio_left':2.8,'measured_yaw_ratio_right':2.4}]),
        Node(package='wheeled_nav',executable='wheeled_command_gate',name='wheeled_command_gate',output='screen',
             parameters=[{'enable_motion':motion,'bridge_dry_run':not motion,
             'max_speed':float(profile['max_speed']),'max_yaw_rate':float(profile['max_yaw_rate']),
             'expected_final_subscribers':1}]),
    ]
    bridge=Path(os.environ.get('WHEELED_BRIDGE_PATH',root/'integrations/ros2_bridge/rostoc.py'))
    if not bridge.is_file():
        raise ValueError('wheel bridge missing: '+str(bridge))
    command=['/usr/bin/python3',str(bridge),'--ros-args','-r','__node:=wheeled_chassis_bridge',
             '-p','port:='+os.environ.get('WHEELED_USB_PORT','auto'),
             '-p','baud_rate:='+os.environ.get('WHEELED_USB_BAUD','115200'),
             '-p','cmd_vel_topic:=/wheeled_nav/cmd_vel','-p','dry_run:='+str(not motion).lower()]
    for key,value in profile.get('bridge_parameters',{}).items():
        command+=['-p',key+':='+str(value)]
    nodes.append(ExecuteProcess(cmd=command,output='screen'))
    handlers=[RegisterEventHandler(OnProcessExit(target_action=node,
              on_exit=[EmitEvent(event=Shutdown(reason='Survey component exited'))])) for node in nodes]
    if rviz:
        nodes.append(Node(package='rviz2',executable='rviz2',name='survey_rviz',
                     arguments=['-d',str(root/'src/navigation/wheeled_survey/config/survey.rviz')]))
    return handlers+nodes


def generate_launch_description():
    root=Path(__file__).resolve().parent.parent
    return LaunchDescription([
        DeclareLaunchArgument('config',default_value=os.environ.get('WHEELED_SURVEY_CONFIG',str(root/'src/navigation/wheeled_survey/config/task1_survey.yaml'))),
        DeclareLaunchArgument('output_directory',default_value=os.environ.get('SURVEY_OUTPUT_DIRECTORY','')),
        DeclareLaunchArgument('enable_motion',default_value='false'),
        DeclareLaunchArgument('start_rviz',default_value='true'),
        DeclareLaunchArgument('start_sensors',default_value='true'),
        OpaqueFunction(function=launch_nodes)])
