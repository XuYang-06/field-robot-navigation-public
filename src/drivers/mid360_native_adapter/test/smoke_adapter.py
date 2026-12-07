#!/usr/bin/env python3
"""Synthetic adapter-only test. Isolated ROS domain/localhost; no control topics."""
import argparse
import array
import json
import math
import os
import pathlib
import signal
import statistics
import struct
import subprocess
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2, PointField


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--executable", required=True)
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument("--points", type=int, default=20000)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or int(os.environ.get("ROS_DOMAIN_ID", "0")) == 0:
        raise RuntimeError("Run only with ROS_LOCALHOST_ONLY=1 and a nonzero isolated ROS_DOMAIN_ID")
    output = pathlib.Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    command = [args.executable, "--ros-args",
               "-p", "input_cloud_topic:=/si_test/lidar", "-p", "input_imu_topic:=/si_test/imu",
               "-p", "output_cloud_topic:=/si_test/cloud", "-p", "output_imu_topic:=/si_test/slam_imu",
               "-p", "output_raw_imu_topic:=/si_test/raw_imu",
               "-r", "/mid360_native_adapter/status:=/si_test/status"]
    log = (output / "adapter.log").open("w")
    child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
    rclpy.init()
    node = Node("synthetic_si_adapter_test")
    imu_seen, cloud_seen = [], []

    def imu_callback(message):
        a = message.linear_acceleration
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        imu_seen.append((stamp, time.time() - stamp, math.sqrt(a.x*a.x+a.y*a.y+a.z*a.z)))

    def cloud_callback(message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        cloud_seen.append((stamp, time.time() - stamp, message.width))

    sub_imu = node.create_subscription(Imu, "/si_test/slam_imu", imu_callback, 1000)
    sub_cloud = node.create_subscription(PointCloud2, "/si_test/cloud", cloud_callback, 20)
    pub_imu = node.create_publisher(Imu, "/si_test/imu", 1000)
    pub_cloud = node.create_publisher(PointCloud2, "/si_test/lidar", 20)
    imu = Imu()
    imu.linear_acceleration.z = 1.0
    cloud = PointCloud2()
    cloud.height, cloud.width, cloud.point_step = 1, args.points, 32
    cloud.row_step = cloud.width * cloud.point_step
    cloud.fields = [PointField(name=n, offset=o, datatype=d, count=1) for n, o, d in [
        ("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7),
        ("tag", 16, 2), ("line", 17, 2), ("timestamp", 24, 8)]]
    data = bytearray(cloud.row_step)
    for i in range(cloud.width):
        struct.pack_into("<ffffBB6xd", data, i*32, 1.0, 2.0, -0.5, 15.0, 0, 2,
                         1e15+i*(1e8/cloud.width))
    cloud.data = array.array("B", data)
    def process_ticks():
        fields = pathlib.Path("/proc/{}/stat".format(child.pid)).read_text().split(")", 1)[1].split()
        return int(fields[11]) + int(fields[12])
    try:
        warmup = time.monotonic()
        while time.monotonic() - warmup < 2:
            rclpy.spin_once(node, timeout_sec=0.01)
        if child.poll() is not None:
            raise RuntimeError("adapter exited: " + (output / "adapter.log").read_text())
        start = time.monotonic()
        ticks_start = process_ticks()
        next_imu, next_cloud = start, start
        imu_sent, cloud_sent = 0, 0
        while time.monotonic() - start < args.duration:
            now = time.monotonic()
            if now >= next_imu:
                imu.header.stamp = node.get_clock().now().to_msg()
                pub_imu.publish(imu)
                imu_sent += 1
                next_imu += 0.005
            if now >= next_cloud:
                cloud.header.stamp = node.get_clock().now().to_msg()
                pub_cloud.publish(cloud)
                cloud_sent += 1
                next_cloud += 0.1
            rclpy.spin_once(node, timeout_sec=0.0005)
        drain = time.monotonic()
        while time.monotonic() - drain < 1:
            rclpy.spin_once(node, timeout_sec=0.005)
        def summarize(rows, sent):
            ages = sorted(row[1] for row in rows)
            stamps = [row[0] for row in rows]
            return {"sent": sent, "received": len(rows), "receive_fraction": len(rows)/max(1, sent),
                    "median_age_s": statistics.median(ages) if ages else None,
                    "p95_age_s": ages[int((len(ages)-1)*0.95)] if ages else None,
                    "stamp_backtracks": sum(b<a for a, b in zip(stamps, stamps[1:]))}
        result = {"synthetic_only": True, "duration_s": args.duration, "cloud_points": cloud.width,
                  "imu": summarize(imu_seen, imu_sent), "cloud": summarize(cloud_seen, cloud_sent),
                  "imu_norm_mean": statistics.mean(row[2] for row in imu_seen) if imu_seen else None}
        result["adapter_cpu_percent_one_core"] = (
            (process_ticks()-ticks_start)/os.sysconf("SC_CLK_TCK")/(time.monotonic()-start)*100)
        status = pathlib.Path("/proc/{}/status".format(child.pid)).read_text().splitlines()
        result["adapter_memory"] = {line.split(":", 1)[0]: line.split(":", 1)[1].strip()
                                    for line in status if line.startswith(("VmRSS:", "VmHWM:"))}
        result["passed"] = (result["imu"]["receive_fraction"] >= 0.98 and
                            result["cloud"]["receive_fraction"] >= 0.95 and
                            result["imu"]["stamp_backtracks"] == 0 and
                            abs((result["imu_norm_mean"] or 0) - 9.81) < 0.01 and
                            result["imu"]["p95_age_s"] < 0.1)
        (output / "smoke_result.json").write_text(json.dumps(result, indent=2))
        print(json.dumps(result, indent=2))
        if not result["passed"]:
            raise RuntimeError("synthetic adapter acceptance failed")
    finally:
        node.destroy_subscription(sub_imu)
        node.destroy_subscription(sub_cloud)
        node.destroy_node()
        rclpy.shutdown()
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.terminate()
                child.wait(timeout=5)
        log.close()


if __name__ == "__main__":
    main()
