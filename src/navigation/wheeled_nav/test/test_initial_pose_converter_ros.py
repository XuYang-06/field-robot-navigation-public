#!/usr/bin/env python3
"""Installed ROS relay regression, isolated from all robot domains/devices."""
import math
import os
import subprocess
import time


def main():
    os.environ.update(ROS_DOMAIN_ID='231', ROS_LOCALHOST_ONLY='1',
                      RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    for key in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                'FASTDDS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(key, None)
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from launch import LaunchContext
    from launch_ros.substitutions import ExecutableInPackage

    executable = ExecutableInPackage(package='wheeled_nav',
        executable='wheeled_initial_pose_converter').perform(LaunchContext())
    assert os.access(executable, os.X_OK), executable
    process = subprocess.Popen([executable, '--ros-args', '-p',
        'sensor_offset_x:=0.30', '-p', 'sensor_offset_y:=0.20'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = rclpy.create_node('isolated_initial_pose_probe')
    received = []
    subscription = node.create_subscription(PoseWithCovarianceStamped,
        '/initialpose', received.append, 10)
    base_pub = node.create_publisher(PoseWithCovarianceStamped,
        '/wheeled_nav/initialpose_base', 10)
    legacy_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    def spin_for(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            assert process.poll() is None, 'Converter exited'
            rclpy.spin_once(node, timeout_sec=.05)

    def wait(predicate):
        until = time.monotonic() + 8.
        while not predicate() and time.monotonic() < until:
            spin_for(.05)
        assert predicate(), 'ROS discovery/delivery timed out'

    try:
        wait(lambda: base_pub.get_subscription_count() == 1 and
             node.count_publishers('/initialpose') == 2 and
             legacy_pub.get_subscription_count() == 1)
        inputs = {name for name, _ in node.get_subscriber_names_and_types_by_node(
            'wheeled_initial_pose_converter', '/')} - {'/parameter_events'}
        outputs = {name for name, _ in node.get_publisher_names_and_types_by_node(
            'wheeled_initial_pose_converter', '/')} - {'/parameter_events', '/rosout'}
        assert inputs == {'/wheeled_nav/initialpose_base'}, inputs
        assert outputs == {'/initialpose'}, outputs
        for index, yaw in enumerate((0., math.pi / 2., math.pi,
                                    -math.pi / 2., math.radians(-143.28733))):
            message = PoseWithCovarianceStamped()
            message.header.frame_id = 'map'
            message.header.stamp.sec = 100 + index
            p, q = message.pose.pose.position, message.pose.pose.orientation
            p.x, p.y, p.z = 10.62, 4.62, -.625
            q.z, q.w = math.sin(yaw / 2.), math.cos(yaw / 2.)
            message.pose.covariance[0] = message.pose.covariance[7] = .25
            message.pose.covariance[35] = .07
            previous = len(received)
            base_pub.publish(message)
            wait(lambda: len(received) > previous)
            actual = received[-1]
            assert actual.header == message.header
            dx = math.cos(yaw) * .30 - math.sin(yaw) * .20
            dy = math.sin(yaw) * .30 + math.cos(yaw) * .20
            assert math.isclose(actual.pose.pose.position.x - dx, p.x, abs_tol=1e-10)
            assert math.isclose(actual.pose.pose.position.y - dy, p.y, abs_tol=1e-10)
            assert actual.pose.pose.position.z == p.z
            assert math.isclose(actual.pose.covariance[0], .25 + dy * dy * .07)
            assert math.isclose(actual.pose.covariance[5], -dy * .07, abs_tol=1e-12)
            spin_for(.15)
            assert len(received) == previous + 1, 'Duplicate conversion or topic loop'
        previous = len(received)
        legacy_pub.publish(message)
        wait(lambda: len(received) > previous)
        spin_for(.2)
        assert len(received) == previous + 1 and received[-1] == message
        for frame in ('odom', 'map'):
            bad = PoseWithCovarianceStamped()
            bad.header.frame_id = frame
            # ROS distributions may default Quaternion.w to 1; make the
            # intended zero-quaternion case explicit rather than relying on it.
            bad.pose.pose.orientation.w = 1. if frame == 'odom' else 0.
            base_pub.publish(bad)
            spin_for(.2)
        assert len(received) == previous + 1, 'Invalid base pose was forwarded'
        print('PASS: installed entrypoint; 5 headings; preserved stamp/z; covariance; '
              'legacy sensor seed unchanged; invalid poses rejected; no output loop; '
              'domain 231 localhost, no hardware or motion nodes')
    finally:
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
    main()
