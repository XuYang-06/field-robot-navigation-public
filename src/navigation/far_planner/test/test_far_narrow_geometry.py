#!/usr/bin/env python3
"""Domain-190 FAR-only narrow passages over angle and sub-voxel phase.

Uses production geometry unless --inflate-cells explicitly records a controlled
baseline override. This checks actual exported path clearance against analytic
wall rectangles; it is not a locomotion, raw-scan or real-robot footprint test.
"""
import argparse
import json
import math
import os
from pathlib import Path
import time

from test_far_graph_routes import Fixture, Empty, cloud, np, rclpy, route_geometry, scene_cloud


def exact_route_geometry(points, rectangles):
    """Continuous segment-to-rectangle distance, including zero-width walls."""
    values = np.asarray(points, dtype=float).reshape(-1, 3)
    if len(values) < 2 or not np.isfinite(values).all():
        return {"valid": False, "reason": "empty_or_nonfinite"}
    minimum = math.inf
    for a, b in zip(values[:-1, :2], values[1:, :2]):
        delta = b-a
        denominator = float(delta @ delta)
        for x0, x1, y0, y1 in rectangles:
            lower, upper = np.array([x0, y0]), np.array([x1, y1])
            enter, leave = 0., 1.
            intersects = True
            for axis in (0, 1):
                if abs(delta[axis]) < 1.e-12:
                    if a[axis] < lower[axis] or a[axis] > upper[axis]:
                        intersects = False
                        break
                else:
                    ends = sorted(((lower[axis]-a[axis])/delta[axis],
                                   (upper[axis]-a[axis])/delta[axis]))
                    enter, leave = max(enter, ends[0]), min(leave, ends[1])
            if intersects and enter <= leave:
                minimum = 0.
                continue
            for endpoint in (a, b):
                minimum = min(minimum, float(np.linalg.norm(np.maximum(
                    np.maximum(lower-endpoint, endpoint-upper), 0.))))
            for vertex in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)):
                difference = np.asarray(vertex)-a
                t = float(np.clip(difference @ delta / denominator, 0., 1.)) if denominator else 0.
                minimum = min(minimum, float(np.linalg.norm(difference-t*delta)))
    lengths = np.linalg.norm(np.diff(values, axis=0), axis=1)
    return {"valid": True, "minimum_clearance_m": minimum,
            "maximum_segment_m": float(max(lengths)), "path_length_m": float(sum(lengths)),
            "distance_method": "continuous_segment_to_axis_aligned_rectangle_after_inverse_rotation"}


def run_case(fixture, name, width, angle, offset, corner=False):
    half = width/2
    if corner:
        walls = [(-2.5, half+.15, -half-.15, -half),
                 (-2.5, -half, half, half+.15),
                 (-half-.15, -half, half, 2.5),
                 (half, half+.15, -half, 2.5)]
        start, target = np.array([-1.5, 0.]), np.array([0., 1.5])
    else:
        walls = [(-2.5, 2.5, half, half+.15), (-2.5, 2.5, -half-.15, -half)]
        start, target = np.array([-1.5, 0.]), np.array([1.5, 0.])
    theta = math.radians(angle)
    rotation = np.array([[math.cos(theta), -math.sin(theta)],
                         [math.sin(theta), math.cos(theta)]])
    offset = np.asarray(offset)
    source = scene_cloud(walls)
    points = np.frombuffer(source.data, dtype=np.float32).reshape(-1, 4).copy()
    points[:, :2] = points[:, :2] @ rotation.T + offset
    world_start, world_goal = start @ rotation.T + offset, target @ rotation.T + offset
    fixture.phase = name
    fixture.body = tuple(world_start)
    fixture.map_message = cloud(points)
    fixture.record("geometry_case", width=width, angle_deg=angle, phase_xy=offset.tolist(),
                   walls=walls, corner=corner, body=fixture.body, goal=world_goal.tolist())
    # Feed the new scene before reset so an old queued snapshot cannot
    # rebuild a stale wall graph between cases with different raster phases.
    fixture.spin(.25)
    fixture.reset_pub.publish(Empty())
    fixture.spin(1.5)
    fixture.goal(tuple(world_goal))
    inspected, accepted = len(fixture.paths), []
    begun = time.monotonic()
    while time.monotonic()-begun < 9.:
        fixture.spin(.1)
        for path in fixture.paths[inspected:]:
            world = np.asarray(path["points"], dtype=float).reshape(-1, 3)
            local = world.copy()
            local[:, :2] = (world[:, :2]-offset) @ rotation
            geometry = exact_route_geometry(local.tolist(), walls)
            valid = bool(geometry.get("valid") and path["frame"] == "map")
            if valid:
                valid = (geometry["minimum_clearance_m"] >= .249 and
                         geometry["maximum_segment_m"] <= .15001 and
                         geometry["path_length_m"] <= (3.7 if corner else 3.2) and
                         np.linalg.norm(world[0, :2]-world_start) <= .02 and
                         np.linalg.norm(world[-1, :2]-world_goal) <= .28)
            if valid:
                accepted.append((path, geometry))
            else:
                accepted.clear()
        inspected = len(fixture.paths)
        if len(accepted) >= 7 and accepted[-1][0]["time"]-accepted[0][0]["time"] >= 1.2:
            return {"passed": True, "width_m": width, "angle_deg": angle,
                    "phase_xy": offset.tolist(), "corner": corner,
                    "minimum_clearance_m": min(g["minimum_clearance_m"] for _, g in accepted),
                    "stable_heartbeats": len(accepted), "route": accepted[-1][0]["points"],
                    "status": fixture.statuses[-1][1]}
    return {"passed": False, "width_m": width, "angle_deg": angle,
            "phase_xy": offset.tolist(), "corner": corner,
            "status": fixture.statuses[-1][1],
            "latest_geometry": geometry if inspected else None}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--install", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--inflate-cells", type=int, choices=(0, 1, 2))
    parser.add_argument("--quick", action="store_true", help="Four diagonal phase cases to select inflation")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ["ROS_LOG_DIR"] = str(args.output.resolve()/"ros_logs")
    rclpy.init()
    fixture = None
    result = {"passed": False, "cases": {}, "scope": "FAR paths only; full-segment analytic wall clearance >= .249 m"}
    try:
        overrides = {} if args.inflate_cells is None else {"c_detector/inflate_cells": args.inflate_cells}
        fixture = Fixture(args.install.resolve(), args.output.resolve(), extra_parameters=overrides)
        result.update(fixture.metadata)
        cases = []
        widths = (.55, .60)
        angles = (45.,) if args.quick else (0., 30., 45., 90.)
        phases = ((0., 0.), (.049, -.049)) if args.quick else ((0., 0.), (.025, .04), (.049, -.049))
        for width in widths:
            for angle in angles:
                for number, phase in enumerate(phases):
                    cases.append((f"straight_w{width:.2f}_a{angle:g}_phase{number}", width, angle, phase, False))
        if not args.quick:
            for width in widths:
                for angle in (0., 30.):
                    cases.append((f"corner_w{width:.2f}_a{angle:g}", width, angle, (.025, .04), True))
        for case in cases:
            measured = run_case(fixture, *case)
            result["cases"][case[0]] = measured
            print(case[0]+": "+json.dumps({key: value for key, value in measured.items() if key != "route"}), flush=True)
        if not args.quick:
            # A zero-thickness wall must retain enough contour topology to
            # route around its end; clearing the map is not a narrow-gap fix.
            for name, obstacle in (
                ("zero_thickness_wall", (0., 0., -.60, .60)),
                ("small_25cm_box", (-.125, .125, -.125, .125)),
            ):
                fixture.phase = name
                fixture.body = (-1.5, 0.)
                fixture.map_message = scene_cloud([obstacle])
                fixture.spin(.25)
                fixture.reset_pub.publish(Empty())
                fixture.spin(1.5)
                fixture.goal((1.5, 0.))
                try:
                    measured = fixture.stable_route([obstacle], (1.5, 0.), timeout=12.)
                    geometry = exact_route_geometry(measured["route"], [obstacle])
                    measured["exact_geometry"] = geometry
                    measured["passed"] = bool(measured["passed"] and geometry["minimum_clearance_m"] >= .249)
                except AssertionError as error:
                    measured = {"passed": False, "error": str(error)}
                result["cases"][name] = measured
                print(name+": "+json.dumps({key: value for key, value in measured.items() if key != "route"}), flush=True)
        result["passed"] = all(case["passed"] for case in result["cases"].values())
    finally:
        if fixture:
            result["max_original_sport_publishers"] = fixture.max_original_sport_publishers
            fixture.close()
        rclpy.shutdown()
        (args.output/"report.json").write_text(json.dumps(result, indent=2)+"\n")
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
