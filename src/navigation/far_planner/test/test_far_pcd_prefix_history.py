#!/usr/bin/env python3
"""Replay recorded PCD simulation odometry/box edits into real FAR on domain 190.

No controller or robot publishes velocity. The trajectory is an imposed history,
not proof of a driven closed loop, and graph scheduling need not equal the GUI.
One goal is published at the start; no goal retransmission can hide a cache lock.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import time

from test_far_graph_routes import Fixture, cloud, np, rclpy


def box_points(box):
    xs = np.linspace(-box['size_x']/2, box['size_x']/2,
                     int(math.ceil(box['size_x']/.05))+1)
    ys = np.linspace(-box['size_y']/2, box['size_y']/2,
                     int(math.ceil(box['size_y']/.05))+1)
    xx, yy, hh = np.meshgrid(xs, ys, [.35, .50, .65], indexing='ij')
    return np.column_stack((xx.ravel()+box['x'], yy.ravel()+box['y'],
                            hh.ravel()+box['z']+.625, hh.ravel())).astype(np.float32)


def describe_path(points, body):
    if len(points) < 2:
        return {'nonempty': False}
    xy = np.asarray(points, dtype=float)[:, :2]
    segments = np.diff(xy, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    turns = []
    for a, b in zip(segments[:-1], segments[1:]):
        if np.linalg.norm(a)*np.linalg.norm(b) > 1.e-8:
            turns.append(abs(math.degrees(math.atan2(a[0]*b[1]-a[1]*b[0], a @ b))))
    remaining, target = 1.2, xy[0].copy()
    for point, length in zip(xy[1:], lengths):
        if length > remaining and length > 1.e-9:
            target += (point-target)*(remaining/length)
            break
        target = point.copy()
        remaining -= length
        if remaining <= 1.e-9:
            break
    return {'nonempty': True, 'points': len(points),
            'start_distance_m': float(np.linalg.norm(xy[0]-body[:2])),
            'nominal_1p2m_carrot_distance_m': float(np.linalg.norm(target-body[:2])),
            'maximum_turn_deg': max(turns, default=0.),
            'path_length_m': float(sum(lengths))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--install', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--terrain', required=True, type=Path)
    parser.add_argument('--trajectory', required=True, type=Path)
    parser.add_argument('--events', required=True, type=Path)
    parser.add_argument('--start-wall', type=float, default=143.3)
    parser.add_argument('--end-wall', type=float, default=190.)
    parser.add_argument('--goal', type=float, nargs=2, default=[-.5528279542922974, -1.909972071647644])
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_LOG_DIR'] = str(args.output.resolve()/'ros_logs')
    rows = list(csv.DictReader(args.trajectory.open()))
    rows = [row for row in rows if args.start_wall <= float(row['wall_s']) <= args.end_wall]
    edits = [event for event in map(json.loads, args.events.read_text().splitlines())
             if event['event'] == 'obstacles_changed' and event['wall_s'] <= args.end_wall]
    static = np.load(args.terrain).copy()
    static[:, 2] += .625
    _, ids = np.unique(np.floor(static[:, :3]/.1).astype(np.int32), axis=0, return_index=True)
    static = static[ids]
    rclpy.init()
    fixture, result = None, {'passed': False, 'goal_publications': 0,
        'scope': 'FAR-only imposed historical odometry; not closed-loop locomotion or exact GUI graph replay'}
    try:
        fixture = Fixture(args.install.resolve(), args.output.resolve(), production_extent=True)
        result.update(fixture.metadata)
        result['history_reproduction_limit'] = (
            'Fresh graph at selected start time; earlier GUI graph/cache state is not serialized. '
            'An older version can pass this replay without reproducing the frozen live hairpin.')
        next_edit, last_wall = 0, float(rows[0]['wall_s'])
        objects = []
        while next_edit < len(edits) and edits[next_edit]['wall_s'] <= last_wall:
            objects = edits[next_edit]['objects']
            next_edit += 1

        def scene():
            arrays = [static] + [box_points(box) for box in objects]
            fixture.map_message = cloud(np.concatenate(arrays))

        def pose(row):
            fixture.body = tuple(float(row[key]) for key in ('x', 'y', 'yaw'))
            fixture.sensor_z = float(row['ground_z'])+.625+.5

        pose(rows[0])
        scene()
        fixture.phase = 'initialize_recorded_scene'
        fixture.spin(3.)
        fixture.goal(args.goal)
        result['goal_publications'] = 1
        fixture.phase = 'historical_poses_and_box_edits'
        for row in rows:
            wall = float(row['wall_s'])
            if wall-last_wall < .19:
                continue
            while next_edit < len(edits) and edits[next_edit]['wall_s'] <= wall:
                objects = edits[next_edit]['objects']
                next_edit += 1
                scene()
                fixture.record('recorded_scene', source_wall_s=wall, objects=objects)
            pose(row)
            fixture.spin(min(.25, wall-last_wall))
            last_wall = wall
        fixture.phase = 'hold_original_stopped_pose_without_reclick'
        held_at = time.monotonic()
        fixture.spin(5.)
        held = [path for path in fixture.paths if path['time'] >= held_at+1.]
        checks = [describe_path(path['points'], fixture.body) for path in held]
        consumed = [status for _, status in fixture.statuses
                    if re.search(r'consumed_verified_corners=[1-9]', status)]
        valid = [check for check in checks if check['nonempty'] and check['start_distance_m'] < .01
                 and check['nominal_1p2m_carrot_distance_m'] > .12]
        result.update(goal=args.goal, start_wall_s=args.start_wall, end_wall_s=args.end_wall,
                      final_body=fixture.body, held_path_checks=checks,
                      consumed_prefix_statuses=consumed,
                      consumed_prefix_observed=bool(consumed),
                      final_status=fixture.statuses[-1][1],
                      max_original_sport_publishers=fixture.max_original_sport_publishers,
                      passed=len(valid) >= 10 and len(valid) == len(checks))
        print(json.dumps({key: value for key, value in result.items()
                          if key not in ('held_path_checks', 'consumed_prefix_statuses', 'production_parameters')},
                         ensure_ascii=False), flush=True)
    finally:
        if fixture:
            fixture.close()
        rclpy.shutdown()
        (args.output/'report.json').write_text(json.dumps(result, indent=2)+'\n')
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
