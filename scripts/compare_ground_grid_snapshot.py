#!/usr/bin/env python3
"""Read-only ROS capture + offline geometry comparison. Never publishes any topic.

The optional 10 cm radius/rear-removal cases run only in a non-ROS executable;
they are not motion profiles and do not model the actual robot footprint.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry, Path as NavPath
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String


def points(message):
    fields = {f.name: f for f in message.fields}
    keys = ("x", "y", "z", "intensity")
    if any(key not in fields or fields[key].datatype != 7 for key in keys):
        raise ValueError("terrain must have float32 XYZ/intensity")
    dtype = np.dtype({"names": keys, "formats": ["<f4"] * 4,
                      "offsets": [fields[key].offset for key in keys],
                      "itemsize": message.point_step})
    return np.ndarray((message.height, message.width), dtype=dtype,
                      buffer=message.data, strides=(message.row_step, message.point_step)).reshape(-1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--analyzer", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=5.)
    parser.add_argument("--sensor-offset-x", type=float, default=.22)
    args = parser.parse_args()
    analyzer = args.analyzer.resolve(strict=True)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node("readonly_ground_grid_comparison_capture")
    messages = {}
    specs = {
        "odom": ("/state_estimation", Odometry),
        "static": ("/far_pcd_terrain_adapter/terrain_local_cloud", PointCloud2),
        "live": ("/terrain_map", PointCloud2),
        "route": ("/far_pcd_terrain_adapter/global_guide_path", NavPath),
        "planner": ("/go2_ground_nav/status", String),
        "gate": ("/go2_ground_nav/gate_status", String),
    }
    received = {}
    def remember(key, message):
        messages[key] = message
        received[key] = time.monotonic()
    subscriptions = [node.create_subscription(typ, topic,
                     lambda msg, key=key: remember(key, msg), qos_profile_sensor_data)
                     for key, (topic, typ) in specs.items()]
    try:
        end = time.monotonic() + args.duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
        if not all(key in messages for key in ("odom", "static", "live", "route")):
            raise RuntimeError("missing pose/terrain/global route: " + repr(list(messages)))
        if any(time.monotonic() - received[key] > 1.2 for key in ("odom", "static", "live", "route")):
            raise RuntimeError("stale snapshot input; no comparison generated")
        if not messages["route"].poses:
            raise RuntimeError("no active global route; no comparison generated")
        if any(messages[key].header.frame_id.lstrip("/") != "map"
               for key in ("odom", "static", "live", "route")):
            raise RuntimeError("snapshot inputs must share map frame")
        pose = messages["odom"].pose.pose
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        bx = pose.position.x - args.sensor_offset_x * math.cos(yaw)
        by = pose.position.y - args.sensor_offset_x * math.sin(yaw)
        goal = messages["route"].poses[-1].pose.position
        snapshot = output / "terrain_snapshot.csv"
        with snapshot.open("w") as stream:
            writer = csv.writer(stream)
            writer.writerow(["pose", bx, by, yaw, goal.x, goal.y])
            for key in ("static", "live"):
                for point in points(messages[key]):
                    values = tuple(float(point[k]) for k in ("x", "y", "z", "intensity"))
                    if all(math.isfinite(value) for value in values):
                        writer.writerow([key, *values])
        result = subprocess.run([str(analyzer), str(snapshot)], check=True,
                                stdout=subprocess.PIPE, universal_newlines=True, timeout=30)
        report = {"scope": "offline geometry only; no ROS publishers or motion commands",
                  "body_xy": [bx, by], "yaw_rad": yaw, "goal_xy": [goal.x, goal.y],
                  "planner_status": messages.get("planner").data if "planner" in messages else None,
                  "gate_status": messages.get("gate").data if "gate" in messages else None,
                  "cases": json.loads(result.stdout)}
        with (output / "comparison.json").open("w") as stream:
            json.dump(report, stream, indent=2, ensure_ascii=False)
        print(json.dumps(report, indent=2, ensure_ascii=False))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
