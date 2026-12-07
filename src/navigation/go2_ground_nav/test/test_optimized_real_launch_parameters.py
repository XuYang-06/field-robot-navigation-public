#!/usr/bin/env python3
"""Inspect optimized defaults and compare navigation at the same speed."""
import math
from pathlib import Path
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch.utilities import perform_substitutions, normalize_to_list_of_substitutions
from unittest.mock import patch
from launch_ros.actions import Node
from test_far_real_launch_parameters import effective_launch
with patch.object(Node, 'execute', side_effect=AssertionError('must not execute nodes')):
    base, _, _ = effective_launch('system_real_robot_pcd_far_navigation.launch.py', {
        'start_rviz':'false', 'maxSpeed':'0.8', 'maxYawRate':'1.0'})
    opt, actions, context = effective_launch('system_real_robot_pcd_far_navigation_optimized.launch.py', {'start_rviz':'false'})
    assert set(base) == set(opt)
    for name in base:
        a, b = dict(base[name]['parameters']), dict(opt[name]['parameters'])
        assert base[name]['remaps'] == opt[name]['remaps'], name
        if name == 'laserMapping':
            assert b.pop('common.con_frame') is False
            assert b.pop('common.cut_frame') is False
            assert 'common.con_frame' not in a and 'common.cut_frame' not in a
            assert a.pop('point_filter_num') == 1
            assert b.pop('point_filter_num') == 2
            assert b.pop('input.imu_queue_depth') == 200
        if name == 'go2_grid_planner':
            # Only the optimized real entry opts in to reliable raw transport
            # and validates source stamps; all planning geometry stays equal.
            assert b.pop('raw.reliable_qos') is True
            assert b.pop('raw.max_source_age') == .5
            assert 'raw.reliable_qos' not in a
            assert 'raw.max_source_age' not in a
        assert a == b, (name, a, b)
    guard=opt['go2_sport_command_gate']['parameters']
    assert guard['enable_motion'] is False and guard['expected_existing_sport_publishers'] == -1
    planner=opt['go2_grid_planner']['parameters']
    assert guard['max_speed'] == planner['control.max_speed'] == .8
    assert guard['max_yaw_rate'] == planner['control.max_yaw_rate'] == 1.
    assert guard['publish_rate_hz'] == 50.
    assert math.isclose(planner['raw.forward_max_x'], 1.24, abs_tol=1e-9)
print('PASS: optimized defaults 0.8 m/s and 1.0 rad/s reach planner and gate; at equal speeds only Point-LIO/raw transport differ; no nodes executed')

expected_root=Path(__file__).resolve().parents[4]
share=Path(get_package_share_directory('vehicle_simulator')).resolve()
assert expected_root in share.parents, (expected_root, share)
executable=Path(get_package_prefix('point_lio_unilidar'))/'lib/point_lio_unilidar/pointlio_mapping'
assert expected_root in executable.resolve().parents, executable.resolve()
rviz=next(node for node in actions if isinstance(node, Node) and perform_substitutions(context, normalize_to_list_of_substitutions(node._Node__node_name)) == 'pcd_ground_grid_rviz')
rviz_arguments=[perform_substitutions(context, normalize_to_list_of_substitutions(arg)) for arg in rviz._Node__arguments]
assert rviz_arguments == ['-d', str(share/'rviz/pcd_far_navigation_real_optimized.rviz')], rviz_arguments
assert (share/'rviz/pcd_far_navigation_real_optimized.rviz').is_file()
print('PASS: package, Point-LIO executable and effective RViz command use the independent optimized root')
