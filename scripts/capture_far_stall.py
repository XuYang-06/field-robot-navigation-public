#!/usr/bin/env python3
"""Read-only FAR/local-planner snapshot for offline stall reproduction."""
import argparse
import csv
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry, Path as NavPath, OccupancyGrid
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from rosidl_runtime_py.convert import message_to_ordereddict
from compare_ground_grid_snapshot import points


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=5.)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('readonly_far_stall_capture')
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    specs = {
        'odom': ('/state_estimation', Odometry, qos_profile_sensor_data),
        'static': ('/far_pcd_terrain_adapter/terrain_local_cloud', PointCloud2, retained),
        'live': ('/terrain_map', PointCloud2, qos_profile_sensor_data),
        'route': ('/far_planner/global_path', NavPath, retained),
        'grid': ('/go2_ground_nav/grid', OccupancyGrid, 10),
        'path': ('/go2_ground_nav/path', NavPath, 10),
        'far': ('/far_planner/status', String, retained),
        'planner': ('/go2_ground_nav/status', String, 10),
        'control': ('/go2_ground_nav/control_status', String, 10),
        'gate': ('/go2_ground_nav/gate_status', String, 10),
        'obstacles': ('/simulation/obstacles/status', String, retained),
    }
    messages, received, counts = {}, {}, {}
    def remember(key, msg):
        messages[key] = msg
        received[key] = time.monotonic()
        counts[key] = counts.get(key, 0) + 1
    subscriptions = [node.create_subscription(typ, topic,
        lambda msg, key=key: remember(key, msg), qos)
        for key, (topic, typ, qos) in specs.items()]
    try:
        end = time.monotonic() + args.duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
        for key in ('odom', 'static', 'live', 'route', 'grid'):
            if key not in messages or time.monotonic() - received[key] > 1.5:
                raise RuntimeError('Missing/stale input: ' + key)
        ages = {key: time.monotonic()-value for key, value in received.items()}
        p = messages['odom'].pose.pose
        q = p.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        bx, by = p.position.x-.22*math.cos(yaw), p.position.y-.22*math.sin(yaw)
        route = messages['route'].poses
        goal = route[-1].pose.position if route else p.position
        with (args.output/'terrain_snapshot.csv').open('w') as stream:
            writer = csv.writer(stream)
            writer.writerow(['pose', bx, by, yaw, goal.x, goal.y])
            for key in ('static', 'live'):
                for point in points(messages[key]):
                    values = [float(point[k]) for k in ('x', 'y', 'z', 'intensity')]
                    if all(math.isfinite(value) for value in values):
                        writer.writerow([key, *values])
        report = {key: message_to_ordereddict(msg) for key, msg in messages.items()
                  if key not in ('static', 'live')}
        report.update(body_pose=[bx, by, yaw], counts=counts,
                      real_sport_publishers=node.count_publishers('/api/sport/request'),
                      ages=ages)
        (args.output/'snapshot.json').write_text(json.dumps(report, indent=2))
        print(json.dumps({key: value for key, value in report.items()
                          if key not in ('odom', 'grid', 'route', 'path')}, indent=2))
        print('route:', [(pose.pose.position.x, pose.pose.position.y) for pose in route])
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
