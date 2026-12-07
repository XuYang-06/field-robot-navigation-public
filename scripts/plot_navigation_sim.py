#!/usr/bin/env python3
"""Plot recorded kinematic A/B trajectories; does not run or command ROS."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result_root", type=Path)
    args = parser.parse_args()
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.6), constrained_layout=True)
    for axis, name, title in zip(axes, ("open", "detour", "near_front_detour"),
                                 ("Straight arrival", "Box detour", "Obstacle 0.60 m ahead")):
        old = args.result_root / ("baseline_near_front" if name == "near_front_detour" else "baseline") / name
        new = args.result_root / "final" / name
        for directory, label, color, style in ((old, "v7 baseline", "#d55e00", "--"),
                                               (new, "v8 fixed", "#0072b2", "-")):
            with (directory / "trajectory.csv").open() as stream:
                rows = list(csv.DictReader(stream))
            axis.plot([float(row["x"]) for row in rows], [float(row["y"]) for row in rows],
                      style, color=color, label=label, linewidth=2)
            result = json.loads((directory / "result.json").read_text())
            x, y, yaw = result["final_body_pose"]
            axis.scatter([x], [y], color=color, s=35, zorder=4)
        if name == "detour":
            axis.add_patch(Rectangle((1.1, -.45), .4, .9, facecolor="#555555", alpha=.8))
        elif name == "near_front_detour":
            axis.add_patch(Rectangle((.60, -.08), .20, .16, facecolor="#555555", alpha=.8))
        snapped = result["snapped_goal_xyz"]
        axis.add_patch(Circle(snapped[:2], .30, fill=False, color="#009e73", linestyle=":"))
        axis.scatter([2.5], [0], marker="x", color="#222222", s=65, label="Clicked goal")
        axis.scatter([snapped[0]], [snapped[1]], marker="*", color="#009e73", s=70, label="Snapped goal / 0.30 m")
        axis.scatter([0], [0], marker="s", facecolor="none", edgecolor="#222222", s=60)
        axis.set(title=title, xlabel="map x [m]", ylabel="map y [m]", xlim=(-.3, 2.95), ylim=(-1.35, 1.05))
        axis.set_aspect("equal")
        axis.grid(alpha=.2)
    axes[0].legend(loc="upper left", fontsize=8)
    fig.suptitle("Actual ROS navigation chain; ideal-pose 2D kinematics, speed limited to 0.10 m/s")
    output = args.result_root / "trajectories.png"
    fig.savefig(output, dpi=180)
    print(output.resolve())


if __name__ == "__main__":
    main()
