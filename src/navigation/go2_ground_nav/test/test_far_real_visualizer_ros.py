#!/usr/bin/env python3
"""Isolated visualizer process regression; never start a navigation/motion node.

Source the wheel ROS overlay, then run with --visualizer pointing to its
installed pcd_far_real_visualizer.py. Only synthetic odometry/grid/reset input
is published, on ROS_DOMAIN_ID=221 with ROS_LOCALHOST_ONLY=1.
"""
import argparse
import math
import os
from pathlib import Path
import subprocess
import sys
import time


def run(args):
    os.environ.update(ROS_DOMAIN_ID='221', ROS_LOCALHOST_ONLY='1',
                      RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    for key in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(key, None)
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from visualization_msgs.msg import Marker, MarkerArray
    from launch import LaunchContext
    from launch_ros.substitutions import ExecutableInPackage

    assert args.visualizer.is_file(), args.visualizer
    # Node resolves the package executable before applying its Python prefix.
    # This catches a non-executable symlink target that Python alone can open.
    launch_executable = Path(ExecutableInPackage(
        package='go2_ground_nav', executable='pcd_far_real_visualizer.py').perform(LaunchContext()))
    assert launch_executable.resolve() == args.visualizer.resolve(), launch_executable
    assert os.access(str(launch_executable), os.X_OK), launch_executable
    process = subprocess.Popen([
        sys.executable, str(launch_executable), '--ros-args',
        '-p', 'robot_ground_offset:=0.85', '-p', 'sensor_offset_x:=0.30',
        '-p', 'sensor_offset_y:=0.20', '-p', 'planning_radius:=0.30',
        '-p', 'odom_topic:=/visualizer_test/odom'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = rclpy.create_node('visualizer_isolation_probe')
    received = {'path': [], 'robot': [], 'grid': []}
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscriptions = [
        node.create_subscription(RosPath, '/far_real/trajectory', received['path'].append, retained),
        node.create_subscription(MarkerArray, '/far_real/robot_markers', received['robot'].append, retained),
        node.create_subscription(MarkerArray, '/far_real/grid_markers', received['grid'].append, retained),
    ]
    odom_pub = node.create_publisher(Odometry, '/visualizer_test/odom', qos_profile_sensor_data)
    grid_pub = node.create_publisher(OccupancyGrid, '/go2_ground_nav/grid', 1)
    reset_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    def wait(predicate, send=None, timeout=12.):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            assert process.poll() is None, 'Visualizer process exited unexpectedly'
            if send is not None:
                send()
            rclpy.spin_once(node, timeout_sec=.10)
        assert predicate(), 'Timed out waiting for visualizer output'

    try:
        wait(lambda: any(name == 'pcd_far_real_visualizer'
                         for name, _ in node.get_node_names_and_namespaces()))
        expected_publishers = {'/far_real/trajectory', '/far_real/robot_markers',
                               '/far_real/grid_markers'}
        expected_inputs = {'/visualizer_test/odom', '/go2_ground_nav/grid', '/initialpose'}

        def publisher_topics():
            return {name for name, _ in node.get_publisher_names_and_types_by_node(
                'pcd_far_real_visualizer', '/')} - {'/parameter_events', '/rosout'}

        def input_topics():
            return {name for name, _ in node.get_subscriber_names_and_types_by_node(
                'pcd_far_real_visualizer', '/')} - {'/parameter_events'}

        # Node discovery can precede discovery of its individual endpoints.
        # Wait for the complete expected set, then still reject any extra topic.
        wait(lambda: expected_publishers <= publisher_topics() and expected_inputs <= input_topics())
        publishers, inputs = publisher_topics(), input_topics()
        assert publishers == expected_publishers, publishers
        assert inputs == expected_inputs, inputs

        odom = Odometry()
        odom.header.frame_id = 'map'
        odom.header.stamp = node.get_clock().now().to_msg()
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = 4., 3., 1.2
        odom.pose.pose.orientation.z = odom.pose.pose.orientation.w = math.sqrt(.5)
        wait(lambda: bool(received['path'] and received['robot']), lambda: odom_pub.publish(odom))
        actual = received['path'][-1]
        assert actual.header == odom.header
        assert math.isclose(actual.poses[-1].pose.position.x, 4.20, abs_tol=1e-9)
        assert math.isclose(actual.poses[-1].pose.position.y, 2.70, abs_tol=1e-9)
        ring, arrow = received['robot'][-1].markers
        assert (ring.ns, ring.id, ring.type, len(ring.points)) == ('live_robot', 0, Marker.LINE_STRIP, 49)
        assert math.isclose(ring.points[0].x, 4.50, abs_tol=1e-9)
        assert math.isclose(ring.points[0].z, .41, abs_tol=1e-9)
        assert math.isclose(arrow.points[-1].y, 3.15, abs_tol=1e-9)

        grid = OccupancyGrid()
        grid.header = odom.header
        grid.info.width, grid.info.height, grid.info.resolution = 3, 2, .1
        grid.info.origin.position.x, grid.info.origin.position.y, grid.info.origin.position.z = 10., -4., .2
        grid.info.origin.orientation.z = grid.info.origin.orientation.w = math.sqrt(.5)
        grid.data = [100, 0, -1, 51, 0, 49]
        wait(lambda: bool(received['grid']), lambda: grid_pub.publish(grid))
        obstacle, free = received['grid'][-1].markers
        assert obstacle.pose == grid.info.origin and obstacle.header == grid.header
        assert len(obstacle.points) == len(free.points) == 2
        assert math.isclose(obstacle.points[0].x, .05, abs_tol=1e-7)
        assert math.isclose(obstacle.points[0].z, .18, abs_tol=1e-9)

        # No inputs except reset during this stage; retained displays must clear.
        for values in received.values():
            values.clear()
        reset = PoseWithCovarianceStamped()
        reset.header.frame_id = 'map'
        wait(lambda: all(received.values()) and not received['path'][-1].poses and
             received['robot'][-1].markers[0].action == Marker.DELETEALL and
             received['grid'][-1].markers[0].action == Marker.DELETEALL,
             lambda: reset_pub.publish(reset))
        print('PASS: independent process preserves geometry, grid cells and reset; '
              'only 3 visualization outputs, no goal/control/snapshot/TF output; domain 221 localhost')
    finally:
        # Terminate only the child this test created.
        process.terminate()
        try:
            output, _ = process.communicate(timeout=5.)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate(timeout=5.)
        node.destroy_node()
        rclpy.shutdown()
        if output:
            print(output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--visualizer', type=Path, required=True)
    run(parser.parse_args())
