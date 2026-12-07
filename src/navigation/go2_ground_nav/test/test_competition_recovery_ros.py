#!/usr/bin/env python3
"""Targeted recovery guards: real planner, synthetic inputs, no Sport gate.

Run after sourcing v14 and pass its planner executable. Fixed localhost Fast
DDS domain 166 is independent of the real robot and full navigation simulations.
Manual odometry snapshots test cancellation/completion; stationary odometry
tests timeout. This is not a closed-loop reach-goal or physical robot test.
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
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Header, String


def cloud(frame, points):
    fields = [PointField(name=name, offset=i * 4, datatype=7, count=1)
              for i, name in enumerate(("x", "y", "z", "intensity"))]
    return PointCloud2(header=Header(frame_id=frame), height=1, width=len(points),
                      fields=fields, is_bigendian=False, point_step=16,
                      row_step=16 * len(points), is_dense=True,
                      data=b"".join(struct.pack("<ffff", *point) for point in points))


class RecoveryFixture:
    def __init__(self, executable, name, timeout=8.):
        self.process = subprocess.Popen([
            executable, "--ros-args", "-p", "competition.enabled:=true",
            "-p", "competition.recovery_enabled:=true",
            "-p", "competition.recovery_max_distance:=0.40",
            "-p", "competition.recovery_speed:=0.06",
            "-p", "competition.recovery_timeout:=" + str(timeout),
            "-p", "grid.inflation_radius:=0.25", "-p", "grid.precise_inflation:=true",
            "-p", "grid.resolution:=0.10", "-p", "grid.minimum_ground_hits:=1",
            "-p", "grid.slope_filter_radius:=1", "-p", "control.max_speed:=0.10",
            "-p", "control.max_yaw_rate:=0.20", "-p", "raw.forward_max_x:=0.60",
            "-p", "raw.forward_half_width:=0.24", "-p", "raw.turning_half_width:=0.28",
            "-p", "raw.obstacle_hold_seconds:=0.35",
            "-p", "global_route.path_topic:=/test/recovery/global_path",
            "-p", "global_route.static_terrain_topic:=/test/recovery/static_terrain"],
            stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
        self.node = rclpy.create_node("isolated_recovery_" + name)
        self.commands, self.statuses = [], []
        self.subscriptions = [self.node.create_subscription(
            TwistStamped, "/go2_ground_nav/cmd_vel_raw",
            lambda message: self.commands.append((time.monotonic(), message.twist.linear.x,
                                                  message.twist.linear.y, message.twist.angular.z)), 10),
            self.node.create_subscription(String, "/go2_ground_nav/control_status",
                                          lambda message: self.statuses.append(message.data), 10)]
        self.odom_pub = self.node.create_publisher(Odometry, "/state_estimation", qos_profile_sensor_data)
        self.terrain_pub = self.node.create_publisher(PointCloud2, "/terrain_map", qos_profile_sensor_data)
        self.raw_pub = self.node.create_publisher(PointCloud2, "/utlidar/transformed_cloud", qos_profile_sensor_data)
        self.ready_pub = self.node.create_publisher(Bool, "/localization_ready", 10)
        self.route_pub = self.node.create_publisher(Path, "/test/recovery/global_path", 10)
        static_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.static_pub = self.node.create_publisher(PointCloud2, "/test/recovery/static_terrain", static_qos)
        self.ground = [(i * .10, j * .10, 0., 0.)
                       for i in range(-30, 31) for j in range(-30, 31)]
        self.live_cloud = cloud("map", self.ground)
        self.obstacles = [(.16, .01, .50, .50), (.17, .02, .50, .50)]
        self.static_cloud = cloud("map", self.ground + self.obstacles)
        self.route = Path()
        self.route.header.frame_id = "map"
        for i in range(21):
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.pose.position.x = i * .10
            pose.pose.orientation.w = 1.
            self.route.poses.append(pose)
        self.empty_route = Path()
        self.empty_route.header.frame_id = "map"

    def run(self, duration, body_x=0., valid_route=True, raw_alive=True,
            ready=True, rear=False, window=.25):
        end = time.monotonic() + duration
        odom = Odometry()
        odom.header.frame_id = "map"
        odom.pose.pose.position.x = body_x + .22
        odom.pose.pose.position.z = .50
        odom.pose.pose.orientation.w = 1.
        points = [(x - body_x - .22, y, 0., 0.) for x, y, _, _ in self.obstacles]
        if rear:
            points.extend([(-.52, .20, 0., 0.), (-.51, .21, 0., 0.)])
        raw_cloud = cloud("body", points)
        while time.monotonic() < end:
            if self.process.poll() is not None:
                raise RuntimeError("planner exited prematurely")
            if self.node.count_publishers("/api/sport/request") != 0:
                raise RuntimeError("Sport publisher detected in isolated test domain")
            self.odom_pub.publish(odom)
            self.static_pub.publish(self.static_cloud)
            self.terrain_pub.publish(self.live_cloud)
            self.ready_pub.publish(Bool(data=ready))
            self.route_pub.publish(self.route if valid_route else self.empty_route)
            if raw_alive:
                self.raw_pub.publish(raw_cloud)
            rclpy.spin_once(self.node, timeout_sec=.02)
            time.sleep(.02)
        return [sample for sample in self.commands if end - window < sample[0] <= end]

    def require(self, condition, reason):
        if not condition:
            raise RuntimeError(reason + "; statuses=" + repr(self.statuses[-8:]) +
                               "; commands=" + repr(self.commands[-8:]))

    def close(self):
        self.node.destroy_node()
        self.process.terminate()
        try:
            self.process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait(timeout=2)


def reverse_only(samples):
    return len(samples) >= 2 and all(-.060001 <= x < -.001 and abs(y) < 1e-8 and abs(w) < 1e-8
                                     for _, x, y, w in samples)


def stopped(samples):
    return len(samples) >= 2 and all(abs(x) + abs(y) + abs(w) < 1e-8
                                     for _, x, y, w in samples)


def cancellation_and_inputs(executable):
    fixture = RecoveryFixture(executable, "cancel")
    try:
        fixture.run(1., valid_route=False)
        fixture.require(reverse_only(fixture.run(.8)), "front intrusion did not start pure reverse recovery")
        print("PASS: front-only clearance intrusion starts bounded negative vx with zero yaw", flush=True)
        fixture.require(reverse_only(fixture.run(.6, body_x=-.10)),
                        "circle exit prematurely ended reverse before turn sweep clearance")
        fixture.require(stopped(fixture.run(.5, body_x=-.10, valid_route=False)),
                        "cancelled global route did not stop recovery")
        fixture.require(reverse_only(fixture.run(.6, body_x=-.10)),
                        "same route resume lost bounded recovery or allowed premature turning")
        print("PASS: empty route stops; same goal resumes original reverse, not premature turning", flush=True)
        fixture.require(stopped(fixture.run(.8, body_x=-.10, raw_alive=False)),
                        "stale raw scan did not stop active recovery")
        fixture.require(reverse_only(fixture.run(.5, body_x=-.10)),
                        "fresh raw scan did not resume retained recovery")
        fixture.require(stopped(fixture.run(.4, body_x=-.10, ready=False)),
                        "localization not-ready did not stop active recovery")
        fixture.require(reverse_only(fixture.run(.5, body_x=-.10)),
                        "localization recovery did not retain reverse state")
        print("PASS: stale raw / localization false produce zero output during recovery", flush=True)
        cleared = fixture.run(.6, body_x=-.38)
        fixture.require(len(cleared) >= 2 and all(x >= -1e-8 for _, x, _, _ in cleared),
                        "fully cleared turn sweep continued reversing")
        print("PASS: full static turn-sweep clearance ends reverse recovery", flush=True)
    finally:
        fixture.close()


def timeout_no_restart(executable):
    fixture = RecoveryFixture(executable, "timeout", timeout=1.)
    try:
        fixture.run(1., valid_route=False)
        fixture.require(reverse_only(fixture.run(.45)), "timeout fixture never actually reversed")
        fixture.require(stopped(fixture.run(.8, valid_route=False)),
                        "cancelled route moved while original timeout expired")
        fixture.require(stopped(fixture.run(.45)),
                        "same-goal resume reset the expired one-second recovery timeout")
        fixture.require("STOP_COMPETITION_RECOVERY_LIMIT" in fixture.statuses,
                        "timeout limit status missing")
        fixture.require(stopped(fixture.run(.8)), "same-goal route heartbeats restarted failed recovery")
        fixture.require(stopped(fixture.run(.3, valid_route=False)), "cancelled failed recovery moved")
        fixture.require(stopped(fixture.run(.6)), "same goal after empty route reset failed budget")
        print("PASS: timeout stops; same-goal heartbeats and cancel/resume cannot restart budget", flush=True)
    finally:
        fixture.close()


def distance_no_restart(executable):
    fixture = RecoveryFixture(executable, "distance")
    try:
        fixture.run(1., valid_route=False)
        fixture.require(reverse_only(fixture.run(.6)), "distance fixture never actually reversed")
        fixture.require(stopped(fixture.run(.5, body_x=-.41)),
                        "odometry beyond 40 cm recovery limit failed to stop")
        fixture.require("STOP_COMPETITION_RECOVERY_LIMIT" in fixture.statuses,
                        "distance limit status missing")
        fixture.require(stopped(fixture.run(.6, body_x=-.10)),
                        "same-goal odometry change restarted distance-limited recovery")
        print("PASS: 40 cm odometry budget stops and remains failed for same goal", flush=True)
    finally:
        fixture.close()


def rear_brake(executable):
    fixture = RecoveryFixture(executable, "rear")
    try:
        fixture.run(1., valid_route=False)
        fixture.require(stopped(fixture.run(.8, rear=True)),
                        "confirmed rear raw brake failed to stop reverse recovery")
        fixture.require(stopped(fixture.run(.8)),
                        "failed reverse attempt restarted after rear brake removed")
        print("PASS: rear raw brake stops reverse and failure remains latched for same goal", flush=True)
    finally:
        fixture.close()


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: test_competition_recovery_ros.py /absolute/path/go2_grid_planner")
    rclpy.init()
    try:
        cancellation_and_inputs(sys.argv[1])
        timeout_no_restart(sys.argv[1])
        distance_no_restart(sys.argv[1])
        rear_brake(sys.argv[1])
        print("Recovery guard integration passed; Sport publishers=0; no Sport gate/hardware.", flush=True)
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
