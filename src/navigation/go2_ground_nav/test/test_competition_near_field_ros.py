#!/usr/bin/env python3
"""Competition planner integration checks; localhost/domain 166, no Sport gate.

Source the tested overlay and pass its go2_grid_planner executable as argv[1].
Only the planner and synthetic inputs run. No hardware driver or Sport publisher
is started. Positive forward motion is required, not merely any nonzero output.
"""

import os
import struct
import subprocess
import sys
import time

os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
os.environ["ROS_DOMAIN_ID"] = "166"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ.pop("CYCLONEDDS_URI", None)

import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Header, String


def cloud(frame, points):
    fields = [PointField(name=name, offset=i * 4, datatype=7, count=1)
              for i, name in enumerate(("x", "y", "z", "intensity"))]
    return PointCloud2(header=Header(frame_id=frame), height=1, width=len(points),
                      fields=fields, is_bigendian=False, point_step=16,
                      row_step=16 * len(points), is_dense=True,
                      data=b"".join(struct.pack("<ffff", *point) for point in points))


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: test_competition_near_field_ros.py /absolute/path/go2_grid_planner")
    executable = sys.argv[1]
    rejected = subprocess.run([
        executable, "--ros-args", "-p", "competition.enabled:=false",
        "-p", "grid.inflation_radius:=0.25"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=5)
    if rejected.returncode == 0 or "unsafe grid or speed parameters" not in rejected.stdout:
        raise RuntimeError("ordinary mode accepted 25 cm circle: " + rejected.stdout)
    print("PASS: ordinary mode rejects competition-only 25 cm radius", flush=True)

    process = subprocess.Popen([
        executable, "--ros-args", "-p", "competition.enabled:=true",
        "-p", "grid.inflation_radius:=0.25", "-p", "grid.precise_inflation:=true",
        "-p", "grid.resolution:=0.10", "-p", "grid.minimum_ground_hits:=1",
        "-p", "grid.slope_filter_radius:=1", "-p", "control.max_speed:=0.10",
        "-p", "control.max_yaw_rate:=0.20", "-p", "raw.forward_max_x:=0.60",
        "-p", "raw.forward_half_width:=0.24", "-p", "raw.turning_half_width:=0.28",
        "-p", "raw.obstacle_hold_seconds:=0.35"],
        stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    rclpy.init()
    node = rclpy.create_node("isolated_competition_near_field_test")
    commands, statuses = [], []
    subscriptions = [node.create_subscription(
        TwistStamped, "/go2_ground_nav/cmd_vel_raw",
        lambda message: commands.append((time.monotonic(), message.twist.linear.x,
                                        message.twist.linear.y, message.twist.angular.z)), 10),
        node.create_subscription(String, "/go2_ground_nav/control_status",
                                 lambda message: statuses.append(message.data), 10)]
    odom_pub = node.create_publisher(Odometry, "/state_estimation", qos_profile_sensor_data)
    terrain_pub = node.create_publisher(PointCloud2, "/terrain_map", qos_profile_sensor_data)
    raw_pub = node.create_publisher(PointCloud2, "/utlidar/transformed_cloud", qos_profile_sensor_data)
    ready_pub = node.create_publisher(Bool, "/localization_ready", 10)
    goal_pub = node.create_publisher(PointStamped, "/goal_point", 10)
    odom = Odometry()
    odom.header.frame_id = "map"
    odom.pose.pose.position.x = .22  # planner subtracts sensor offset: body centre at zero
    odom.pose.pose.position.z = .50
    odom.pose.pose.orientation.w = 1.0
    ground_points = [(i * .10, j * .10, 0., 0.)
                     for i in range(-30, 31) for j in range(-30, 31)]
    terrain = cloud("map", ground_points)
    # Raw points are in sensor-centred body coordinates, so cx = rawx + .22.
    rear_points = [(-.52, .20, 0.), (-.51, .21, 0.)]
    # .60 is the strict upper brake boundary; use .58/.59 so both are inside.
    front_points = [(.36, 0., 0.), (.37, .01, 0.)]

    def run(points, duration, goal_xy=None, window=.25):
        started = time.monotonic()
        end = started + duration
        raw = cloud("body", [tuple(point) + (0.,) for point in points])
        goal = PointStamped()
        goal.header.frame_id = "map"
        if goal_xy is not None:
            goal.point.x, goal.point.y = goal_xy
        while time.monotonic() < end:
            if process.poll() is not None:
                raise RuntimeError("competition planner exited prematurely")
            if node.count_publishers("/api/sport/request") != 0:
                raise RuntimeError("Sport publisher detected in isolated test domain")
            odom_pub.publish(odom)
            terrain_pub.publish(terrain)
            raw_pub.publish(raw)
            ready_pub.publish(Bool(data=True))
            # Send each goal briefly; continuous goals clear the local path.
            if goal_xy is not None and time.monotonic() - started < .30:
                goal_pub.publish(goal)
            rclpy.spin_once(node, timeout_sec=.02)
            time.sleep(.02)
        return [sample for sample in commands if end - window < sample[0] <= end]

    def require(condition, reason):
        if not condition:
            raise RuntimeError(reason + "; statuses=" + repr(statuses[-6:]) +
                               "; commands=" + repr(commands[-6:]))

    def forward_only(samples):
        return len(samples) >= 2 and all(x > .001 and abs(y) < 1e-8 and abs(w) < 1e-8
                                         for _, x, y, w in samples)

    def stopped(samples):
        return len(samples) >= 2 and all(abs(x) + abs(y) + abs(w) < 1e-8
                                         for _, x, y, w in samples)

    try:
        # Discover participants before publishing the first goal.
        run([], 1.0)
        require(forward_only(run(rear_points, 1.5, goal_xy=(2., 0.))),
                "rear-only competition scene did not produce sustained straight forward motion")
        require("COMPETITION_STRAIGHT_DEPARTURE" in statuses,
                "competition departure status missing")
        print("PASS: supported rear obstacle permits sustained vx>0 with angular velocity zero", flush=True)
        # The confirmed pair disappears, but the .35 s hold latch remains.
        require(forward_only(run([], .24, window=.24)),
                "rear obstacle hold latch reintroduced stop or yaw during straight departure")
        print("PASS: held rear latch permits straight departure without rotation", flush=True)
        require(stopped(run(rear_points + front_points, 1.1)),
                "simultaneous front brake and rear obstacle did not fully stop")
        print("PASS: front brake is not bypassed by rear straight-departure policy", flush=True)
        oblique_samples = run(rear_points, 1.2, goal_xy=(2., -1.))
        require(forward_only(oblique_samples) and
                all(x <= .050001 for _, x, _, _ in oblique_samples),
                "oblique positive-approach path still blocked or uncapped while turning vetoed")
        print("PASS: oblique positive-approach path permits vx>0 capped at 0.05 m/s, yaw=0", flush=True)
        require(stopped(run(rear_points, 1.2, goal_xy=(0., 2.))),
                "turn-required goal introduced motion with rear turning obstacle")
        print("PASS: turn-required goal keeps vx=0 and yaw=0 with rear obstacle", flush=True)
        terrain = cloud("map", ground_points + [(.0, .20, .50, .50), (.01, .21, .50, .50)])
        require(stopped(run(rear_points, 1.2, goal_xy=(2., 0.))),
                "actual start blocked within 25 cm was bypassed")
        print("PASS: occupied actual start inside 25 cm still stops", flush=True)
        terrain = cloud("map", ground_points)
        require(forward_only(run(rear_points, 1.2)),
                "cleared geometry did not recover straight departure")
        print("PASS: valid supported geometry recovers positive forward motion", flush=True)
        print("Integration checks passed; Sport publishers=0; no Sport gate was started.", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=2)


if __name__ == "__main__":
    main()
