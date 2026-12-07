"""Opt-in overlay of the installed navigation launch; never edits the legacy file.

Intercept only Node construction for the named MID360 adapter and Point-LIO.
All route, localization, safety and speed settings come from the existing launch.
This deliberately fails if the base launch no longer has the expected two nodes.
"""
import importlib.util
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def make_profile_description(base, profile):
    counts = {"adapter": 0, "lio": 0}

    def profile_node(**kwargs):
        if (kwargs.get("package"), kwargs.get("executable"), kwargs.get("name")) == (
            "transform_sensors", "livox_mid360_adapter", "livox_mid360_adapter"
        ):
            counts["adapter"] += 1
            kwargs = dict(kwargs)
            kwargs.update(package="mid360_native_adapter", executable="mid360_native_adapter")
            kwargs["parameters"] = list(kwargs.get("parameters", [])) + [
                profile["livox_mid360_adapter"]["ros__parameters"]
            ]
        elif (kwargs.get("package"), kwargs.get("name")) == ("point_lio_unilidar", "laserMapping"):
            counts["lio"] += 1
            kwargs = dict(kwargs)
            kwargs["parameters"] = list(kwargs.get("parameters", [])) + [
                profile["laserMapping"]["ros__parameters"]
            ]
        return Node(**kwargs)

    original = base.Node
    try:
        base.Node = profile_node
        description = base.generate_launch_description()
    finally:
        base.Node = original
    if counts != {"adapter": 1, "lio": 1}:
        raise RuntimeError("Base launch incompatible with MID360 SI profile: " + str(counts))
    return description


def generate_launch_description():
    filename = Path(get_package_share_directory("vehicle_simulator")) / "launch" / (
        "system_real_robot_with_route_planner_initial_localization.launch.py"
    )
    spec = importlib.util.spec_from_file_location("_mid360_si_base_launch", str(filename))
    base = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(base)
    config = Path(get_package_share_directory("mid360_native_adapter")) / "config/mid360_si.yaml"
    with config.open(encoding="utf-8") as stream:
        profile = yaml.safe_load(stream)
    return make_profile_description(base, profile)
