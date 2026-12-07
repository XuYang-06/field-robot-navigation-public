#!/usr/bin/env python3
"""Domain-190 FAR-only diagnostic replay of a recorded synthetic motion case.

Replays measured body odometry and the original box insertion, not commands;
the original closed-loop run remains the authority for actual locomotion.
"""
import argparse
import json
import os
from pathlib import Path

from test_far_graph_routes import Fixture, cloud, np, rclpy, route_geometry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--install", required=True, type=Path)
    parser.add_argument("--case", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--expect-retained", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ["ROS_LOG_DIR"] = str(args.output.resolve()/"ros_logs")
    samples = [json.loads(line) for line in (args.case/"trajectory.jsonl").read_text().splitlines()]
    events = json.loads((args.case/"events.json").read_text())
    added = next(event for event in events if event["type"] == "added_obstacle_in_motion")
    ground = np.array([(i*.075, j*.075, 0., 0.) for i in range(-20, 65)
                       for j in range(-30, 31)], dtype=np.float32)
    x0, x1, y0, y1 = added["box"]
    xs, ys = np.linspace(-.2, .2, 9), np.linspace(-.2, .2, 9)
    xx, yy, zz = np.meshgrid(xs, ys, [.35, .5, .65], indexing="ij")
    box = np.column_stack((xx.ravel(), yy.ravel(), zz.ravel(), zz.ravel())).astype(np.float32)
    box[:, 0] += (x0+x1)/2
    box[:, 1] += (y0+y1)/2
    box[:, 2] += .025
    rclpy.init()
    fixture = None
    try:
        fixture = Fixture(args.install.resolve(), args.output.resolve(), production_extent=True)
        fixture.phase = "recorded_origin_replay"
        fixture.body = (0., 0., 0.)
        fixture.map_message = cloud(ground)
        fixture.spin(4.)
        fixture.goal((3., 0.))
        previous = samples[0]["t"]
        for sample in samples:
            # First 12 seconds capture the approach; hold the final stopped
            # position afterwards rather than repeating a 60-second stall.
            if sample["t"] > 14.:
                break
            if sample["t"] >= added["t"]:
                fixture.map_message = cloud(np.concatenate((ground, box)))
            fixture.body = (sample["x"], sample["y"], sample["yaw"])
            fixture.spin(max(.01, sample["t"]-previous))
            previous = sample["t"]
        fixture.spin(4.)
        result = {**fixture.metadata, "case": str(args.case), "body": fixture.body,
                  "final_status": fixture.statuses[-1][1],
                  "latest_nonempty_route": next((path for path in reversed(fixture.paths) if path["points"]), None)}
        if args.expect_retained:
            route = result["latest_nonempty_route"]
            geometry = route_geometry(route["points"] if route else [], [added["box"]])
            result["route_geometry"] = geometry
            result["passed"] = ("PATH_OK" in result["final_status"] and
                                "retained_verified_corner=1" in result["final_status"] and
                                geometry.get("minimum_clearance_m", 0.) >= .24)
        (args.output/"report.json").write_text(json.dumps(result, indent=2)+"\n")
        print(result["final_status"], flush=True)
        if args.expect_retained and not result["passed"]:
            raise AssertionError("Corner-retention regression failed")
    finally:
        if fixture:
            fixture.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
