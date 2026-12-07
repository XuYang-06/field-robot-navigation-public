#!/usr/bin/env python3
"""Synthetic planner regression; localhost/domain 166, no Sport command gate.

Source the tested overlay, then pass the go2_grid_planner executable as argv[1].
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
                      data=b"".join(struct.pack("<ffff", *p) for p in points))


def main():
    proc = subprocess.Popen([
        sys.argv[1], "--ros-args", "-p", "raw.forward_half_width:=0.30",
        "-p", "raw.turning_half_width:=0.28", "-p", "raw.obstacle_hold_seconds:=0.35",
        "-p", "grid.minimum_ground_hits:=1", "-p", "control.max_speed:=0.10",
        "-p", "raw.forward_max_x:=0.70",
        "-p", "grid.slope_filter_radius:=1",
        "-p", "grid.inflation_radius:=0.35", "-p", "grid.precise_inflation:=true"])
    rclpy.init()
    node = rclpy.create_node("isolated_near_field_test")
    commands, statuses = [], []
    subscriptions = [node.create_subscription(
        TwistStamped, "/go2_ground_nav/cmd_vel_raw",
        lambda m: commands.append((time.monotonic(), m.twist.linear.x, m.twist.angular.z)), 10),
        node.create_subscription(String, "/go2_ground_nav/control_status",
                                 lambda m: statuses.append(m.data), 10)]
    odom_pub = node.create_publisher(Odometry, "/state_estimation", qos_profile_sensor_data)
    terrain_pub = node.create_publisher(PointCloud2, "/terrain_map", qos_profile_sensor_data)
    raw_pub = node.create_publisher(PointCloud2, "/utlidar/transformed_cloud", qos_profile_sensor_data)
    ready_pub = node.create_publisher(Bool, "/localization_ready", 10)
    goal_pub = node.create_publisher(PointStamped, "/goal_point", 10)
    odom = Odometry()
    odom.header.frame_id = "map"
    odom.pose.pose.position.x = 0.22
    odom.pose.pose.position.z = 0.5
    odom.pose.pose.orientation.w = 1.0
    goal = PointStamped()
    goal.header.frame_id = "map"
    goal.point.x = 2.0
    ground_points = [(-8 + (i + .5) * .15, -8 + (j + .5) * .15, 0., 0.)
                     for i in range(32, 75) for j in range(32, 75)]
    terrain = cloud("map", ground_points)

    def run(points, duration, send_goal=False):
        end = time.monotonic() + duration
        raw = cloud("body", [tuple(p) + (0.,) for p in (points or [])])
        while time.monotonic() < end:
            if proc.poll() is not None:
                raise RuntimeError("planner exited prematurely")
            odom_pub.publish(odom)
            terrain_pub.publish(terrain)
            ready_pub.publish(Bool(data=True))
            if points is not None:
                raw_pub.publish(raw)
            if send_goal:
                goal_pub.publish(goal)
            rclpy.spin_once(node, timeout_sec=.02)
            time.sleep(.02)
        return [(t, x, w) for t, x, w in commands if t > end - .2]

    def moving(samples):
        return bool(samples) and any(abs(x) + abs(w) > .001 for _, x, w in samples)

    def stopped(samples):
        return bool(samples) and all(abs(x) + abs(w) < 1e-8 for _, x, w in samples)

    def require(condition, message):
        if not condition:
            raise RuntimeError(message + " statuses=" + repr(statuses[-5:]))

    try:
        run([], 1.5, send_goal=True)
        require(moving(run([(.58756, .35626, 0.), (.61868, .35844, 0.)], .8)),
                "side wall still vetoes valid path")
        print("PASS: observed side-wall pair no longer vetoes valid path")
        require(moving(run([(.625, -.285, .20), (.629, -.28, .21)], .8)),
                "84 cm corner still vetoes valid path")
        print("PASS: observed 84 cm side-corner pair no longer vetoes valid path")
        require(stopped(run([(.38, 0., 0.), (.39, .01, 0.)], .8)),
                "supported frontal obstacle did not stop")
        print("PASS: supported frontal obstacle still stops")
        clear_start = time.monotonic()
        require(moving(run([], .7)), "clear did not resume")
        resumed = next(t for t, x, w in commands
                       if t > clear_start and abs(x) + abs(w) > .001)
        require(.2 <= resumed - clear_start < .7, "incorrect obstacle hold")
        print("PASS: clear resumes after hold, measured %.3f s" % (resumed - clear_start))
        require(stopped(run([(-.52, .20, 0.), (-.51, .21, 0.)], .8)),
                "close turning obstacle ignored")
        print("PASS: close rear/turning obstacle still stops")
        require(moving(run([(.38, 0., 0.)], .8)), "isolated return latched stop")
        print("PASS: isolated return does not latch stop")
        terrain = cloud("map", ground_points + [(.04, .36, .5, .5), (.045, .365, .5, .5)])
        require(moving(run([], .8)), "36 cm static side obstacle falsely occupied start")
        print("PASS: 36 cm static side obstacle allows clearance-checked path")
        terrain = cloud("map", ground_points + [(0., .34, .5, .5), (.01, .34, .5, .5)])
        require(stopped(run([], .8)), "obstacle inside 35 cm did not stop")
        print("PASS: occupied actual start stops instead of planning from a fake start")
        terrain = cloud("map", ground_points)
        require(moving(run([], .8)), "cleared static start did not recover")
        terrain = cloud("map", [(x, y, .05 if int(round((x + 8 - .075) / .15)) % 2 else 0., h)
                                for x, y, z, h in ground_points])
        require(moving(run([], .8)), "quantized flat ground still breaks the route")
        print("PASS: 5 cm floor quantization no longer breaks flat-ground path")
        terrain = cloud("map", [(x, y, .12 if x >= 1.0 else 0., h)
                                for x, y, z, h in ground_points])
        require(stopped(run([], .8)), "real 12 cm step was smoothed away")
        print("PASS: actual 12 cm step still blocks the path")
        terrain = cloud("map", ground_points)
        require(moving(run([], .8)), "cleared step did not recover")
        require(stopped(run(None, .9)), "raw cloud dropout did not stop")
        print("PASS: raw cloud dropout still stops")
        print("Integration checks passed; no Sport gate was started.")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        proc.terminate()
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=2)


if __name__ == "__main__":
    main()
