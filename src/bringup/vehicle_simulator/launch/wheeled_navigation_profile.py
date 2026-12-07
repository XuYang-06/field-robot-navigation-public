"""Measured wheeled-base profile; pure validation, no ROS or serial imports."""
import argparse
import importlib.util
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


REQUIRED_MEASUREMENTS = (
    "base_length", "base_width", "footprint_margin", "sensor_offset_x",
    "sensor_offset_y", "robot_ground_offset", "mid360_roll", "mid360_pitch",
    "mid360_yaw", "mid360_x", "mid360_y", "mid360_z", "raw_min_rel_z",
    "raw_max_rel_z", "raw_min_range", "terrain_min_rel_z", "terrain_max_rel_z",
    "ground_height_tolerance", "max_step_height", "max_slope", "free_height",
    "obstacle_height", "obstacle_max_height",
)
CONFIRMATIONS = ("geometry_confirmed", "calibration_confirmed", "stm32_watchdog_confirmed")


def parse_bool(value, name):
    if isinstance(value, bool):
        return value
    if str(value).lower() in ("true", "1"):
        return True
    if str(value).lower() in ("false", "0"):
        return False
    raise ValueError(name + " must be true or false")


def wheeled_self_filter_parameters(profile):
    """Mask only the measured body prism in the adapter's aligned sensor frame.

    The mounting rotation is already applied before the adapter tests its box.
    Body dimensions are physical extents; planning radius and clearance margin
    must never enlarge the region whose sensor returns are deleted. Only the
    explicit, bounded self_filter_margin_xy may widen it.
    """
    enabled = profile.get("self_filter_enabled", False)
    if not isinstance(enabled, bool):
        raise ValueError("self_filter_enabled must be an explicit boolean")
    surface_path = profile.get("self_filter_surface_path", "")
    if not isinstance(surface_path, str):
        raise ValueError("self_filter_surface_path must be a string")
    if surface_path and (not Path(surface_path).is_absolute() or not Path(surface_path).is_file()):
        raise ValueError("self_filter_surface_path must resolve to an existing absolute file")
    parameters = {"filter_box_enabled": enabled, "self_filter_surface_path": surface_path}
    if not enabled:
        return parameters
    values = {}
    for key in ("base_length", "base_width", "sensor_offset_x", "sensor_offset_y",
                "robot_ground_offset", "self_filter_body_z_min", "self_filter_body_z_max"):
        value = profile.get(key)
        if (isinstance(value, bool) or not isinstance(value, (int, float)) or
                not math.isfinite(value)):
            raise ValueError("Invalid finite self-filter geometry: " + key)
        values[key] = float(value)
    if min(values["base_length"], values["base_width"], values["robot_ground_offset"]) <= 0.:
        raise ValueError("Self-filter body dimensions and mounting height must be positive")
    if not (0. < values["self_filter_body_z_min"] < values["self_filter_body_z_max"] <=
            values["robot_ground_offset"]):
        raise ValueError("Self-filter body heights must satisfy 0 < min < max <= sensor height")
    # Current wheel profiles retain the LiDAR origin (adapter XYZ translation
    # is zero); the planners apply these body offsets exactly once as well.
    # Optional measured margin for parts protruding just past the base outline
    # (2026-10-22: a return at body x=0.29-0.30 m sat on the 0.29 m box edge).
    margin = profile.get("self_filter_margin_xy", 0.0)
    if (isinstance(margin, bool) or not isinstance(margin, (int, float)) or
            not math.isfinite(margin) or not 0. <= margin <= 0.10):
        raise ValueError("self_filter_margin_xy must be within [0, 0.10] m")
    half_length = values["base_length"] / 2. + float(margin)
    half_width = values["base_width"] / 2. + float(margin)
    parameters.update({
        "x_filter_min": -half_length - values["sensor_offset_x"],
        "x_filter_max": half_length - values["sensor_offset_x"],
        "y_filter_min": -half_width - values["sensor_offset_y"],
        "y_filter_max": half_width - values["sensor_offset_y"],
        "z_filter_min": values["self_filter_body_z_min"] - values["robot_ground_offset"],
        "z_filter_max": values["self_filter_body_z_max"] - values["robot_ground_offset"],
    })
    return parameters


def load_wheeled_profile(filename, enable_motion=False, bridge_dry_run=True):
    """Reject unknown dimensions rather than borrowing Go2 geometry."""
    profile_path = Path(filename).expanduser().resolve()
    with profile_path.open(encoding="utf-8") as source:
        document = yaml.safe_load(source)
    if not isinstance(document, dict) or not isinstance(document.get("wheeled_base"), dict):
        raise ValueError("wheeled_config must contain a wheeled_base mapping")
    profile = dict(document["wheeled_base"])
    surface_path = profile.get("self_filter_surface_path", "")
    if not isinstance(surface_path, str):
        raise ValueError("self_filter_surface_path must be a string")
    if surface_path:
        path = Path(surface_path).expanduser()
        if not path.is_absolute():
            path = profile_path.parent / path
        profile["self_filter_surface_path"] = str(path.resolve())
    else:
        profile["self_filter_surface_path"] = ""
    missing = [key for key in REQUIRED_MEASUREMENTS if profile.get(key) is None]
    if missing:
        raise ValueError("Wheel measurements are not configured: " + ", ".join(missing))
    for key in REQUIRED_MEASUREMENTS + ("max_speed", "max_yaw_rate"):
        value = profile.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError("Invalid finite numeric wheel parameter: " + key)
        profile[key] = float(value)
    for key in ("base_length", "base_width", "robot_ground_offset", "raw_min_range",
                "ground_height_tolerance", "max_step_height", "max_slope", "free_height",
                "obstacle_height", "obstacle_max_height", "max_speed", "max_yaw_rate"):
        if profile[key] <= 0.0:
            raise ValueError(key + " must be positive")
    if profile["footprint_margin"] < 0.0:
        raise ValueError("footprint_margin must be nonnegative")
    profile["self_filter_enabled"] = profile.get("self_filter_enabled", False)
    wheeled_self_filter_parameters(profile)
    for lower, upper in (("raw_min_rel_z", "raw_max_rel_z"),
                         ("terrain_min_rel_z", "terrain_max_rel_z"),
                         ("free_height", "obstacle_height"),
                         ("obstacle_height", "obstacle_max_height")):
        if profile[lower] >= profile[upper]:
            raise ValueError(lower + " must be smaller than " + upper)
    if profile["ground_height_tolerance"] >= profile["robot_ground_offset"]:
        raise ValueError("ground_height_tolerance must be smaller than robot_ground_offset")
    if profile["max_speed"] > 3.0 or profile["max_yaw_rate"] > 1.0:
        raise ValueError("Wheel navigation limits are at most 3.0 m/s and 1.0 rad/s")
    reported_max = profile.get("reported_base_max_speed")
    if reported_max is not None:
        if (isinstance(reported_max, bool) or not isinstance(reported_max, (int, float)) or
                not math.isfinite(reported_max) or reported_max <= 0):
            raise ValueError("reported_base_max_speed must be a finite positive number or null")
        if profile["max_speed"] > reported_max:
            raise ValueError("max_speed exceeds reported_base_max_speed")
    body_radius = math.hypot(profile["base_length"] / 2.0, profile["base_width"] / 2.0)
    radius = body_radius + profile["footprint_margin"]
    override = profile.get("planning_radius_override")
    if override is not None:
        if (isinstance(override, bool) or not isinstance(override, (int, float)) or
                not math.isfinite(override)):
            raise ValueError("planning_radius_override must be a finite number or null")
        radius = float(override)
    if not 0.25 <= radius <= 0.60:
        raise ValueError("Wheel planning radius must be in [0.25, 0.60] m")
    profile["planning_radius"] = radius
    profile["body_circumscribed_radius"] = body_radius
    profile["planning_radius_covers_body"] = radius >= body_radius
    # Speed and sensing must grow together. An explicit shorter range is an
    # error rather than silently authorizing a sweep beyond observed geometry.
    minimum_range = radius + 1.2 * profile["max_speed"] + 0.03
    optional_defaults = {
        "grid_half_width": 8.0,
        "control_lookahead": 1.0,
        "route_check_horizon": max(3.0, minimum_range),
        "raw_forward_max_x": max(3.0, minimum_range),
        "raw_guard_radius": max(3.0, minimum_range),
        "max_linear_acceleration": 1.0,
        "max_yaw_acceleration": 2.0,
    }
    for key, default in optional_defaults.items():
        value = profile.get(key, default)
        if (isinstance(value, bool) or not isinstance(value, (int, float)) or
                not math.isfinite(value) or value <= 0):
            raise ValueError(key + " must be a finite positive number")
        profile[key] = float(value)
    if not 2.0 <= profile["grid_half_width"] <= 25.0:
        raise ValueError("grid_half_width must be in [2.0, 25.0] m")
    if not 0.15 <= profile["control_lookahead"] <= profile["grid_half_width"] - 1.0:
        raise ValueError("control_lookahead exceeds the supported grid extent")
    if not max(0.60, minimum_range) <= profile["raw_forward_max_x"] <= profile["grid_half_width"] - 1.0:
        raise ValueError("raw_forward_max_x must cover the 1.2 s motion sweep within the grid")
    if not profile["raw_forward_max_x"] <= profile["raw_guard_radius"] <= profile["grid_half_width"]:
        raise ValueError("raw_guard_radius must cover raw_forward_max_x within the grid")
    if not max(0.5, minimum_range, profile["control_lookahead"]) <= profile["route_check_horizon"] <= profile["grid_half_width"] - 1.0:
        raise ValueError("route_check_horizon must cover the motion sweep and lookahead within the grid")
    if profile["max_linear_acceleration"] > 3.0 or profile["max_yaw_acceleration"] > 6.0:
        raise ValueError("Wheel acceleration limits are at most 3.0 m/s² and 6.0 rad/s²")
    for key in CONFIRMATIONS:
        if not isinstance(profile.get(key), bool):
            raise ValueError(key + " must be an explicit boolean")
    if profile.get("can_spin_in_place") is not None and not isinstance(profile["can_spin_in_place"], bool):
        raise ValueError("can_spin_in_place must be true, false or null")
    enable_motion = parse_bool(enable_motion, "enable_motion")
    bridge_dry_run = parse_bool(bridge_dry_run, "bridge_dry_run")
    if not enable_motion and not bridge_dry_run:
        raise ValueError("USB output requires enable_motion=true; shadow mode requires bridge_dry_run=true")
    motion_mode = profile.get("motion_mode", "commissioned")
    if motion_mode not in ("commissioned", "commissioning"):
        raise ValueError("motion_mode must be commissioned or commissioning")
    profile["motion_mode"] = motion_mode
    if enable_motion:
        # A bounded commissioning profile tests the real command/USB chain
        # without declaring unmeasured geometry or SI speed calibration done.
        # Its independent bridge validator enforces the small trial envelope.
        required = (("stm32_watchdog_confirmed",) if motion_mode == "commissioning"
                    else CONFIRMATIONS)
        missing_confirmations = [key for key in required if not profile[key]]
        if profile.get("can_spin_in_place") is not True:
            missing_confirmations.append("can_spin_in_place")
        if missing_confirmations:
            raise ValueError("Wheel motion is not commissioned: " + ", ".join(missing_confirmations))
    spec = importlib.util.spec_from_file_location("wheeled_bridge_profile",
        Path(__file__).resolve().with_name("wheeled_bridge_profile.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    profile["bridge_parameters"] = module.resolve_bridge_parameters(profile, enable_motion=enable_motion)
    return profile


def apply_wheeled_navigation_profile(profile, planner=None, adapter=None, bridge=None, far=None):
    radius = profile["planning_radius"]
    height = profile["robot_ground_offset"]
    tolerance = profile["ground_height_tolerance"]
    if planner is not None:
        planner.update({
            "competition.enabled": False, "competition.recovery_enabled": False,
            "robot.platform": "wheeled",
            "grid.inflation_radius": radius, "grid.precise_inflation": True,
            "grid.half_width": profile["grid_half_width"],
            "robot.sensor_offset_x": profile["sensor_offset_x"],
            "robot.sensor_offset_y": profile["sensor_offset_y"],
            "control.max_speed": profile["max_speed"],
            "control.max_yaw_rate": profile["max_yaw_rate"],
            "control.max_linear_acceleration": profile["max_linear_acceleration"],
            "control.max_yaw_acceleration": profile["max_yaw_acceleration"],
            "control.lookahead": profile["control_lookahead"],
            "global_route.lookahead": profile["route_check_horizon"],
            "control.allow_reverse": False,
            "unified_route.minimum_speed": 0.0, "unified_route.minimum_yaw_rate": 0.0,
            "grid.max_step_height": profile["max_step_height"],
            "grid.max_slope": profile["max_slope"],
            "grid.free_height": profile["free_height"],
            "grid.obstacle_height": profile["obstacle_height"],
            "raw.min_rel_z": profile["raw_min_rel_z"],
            "raw.max_rel_z": profile["raw_max_rel_z"],
            "raw.min_range": profile["raw_min_range"],
            "raw.forward_half_width": radius, "raw.turning_half_width": radius,
            "raw.forward_max_x": profile["raw_forward_max_x"],
            "raw.guard_radius": profile["raw_guard_radius"],
            "raw.turning_use_planning_radius": True,
        })
    if adapter is not None:
        adapter.update({
            "global_route.body_clearance_radius": radius,
            "global_route.preferred_clearance_radius": radius,
            "dynamic_obstacles.clearance_radius": radius,
            "layer_tracking.sensor_offset_x": profile["sensor_offset_x"],
            "layer_tracking.sensor_offset_y": profile["sensor_offset_y"],
            "layer_tracking.robot_ground_offset": height,
            "layer_tracking.search_below_min": height - tolerance,
            "layer_tracking.search_below_max": height + tolerance,
            "surface.max_height_delta": profile["max_step_height"],
            "surface.max_slope_deg": math.degrees(profile["max_slope"]),
            "surface.stair_enabled": False,
            "obstacle.min_height_above_ground": profile["obstacle_height"],
            "obstacle.max_height_above_ground": profile["obstacle_max_height"],
            "dynamic_obstacles.obstacle_height_threshold": profile["obstacle_height"],
            "dynamic_obstacles.minimum_height_above_surface": profile["obstacle_height"],
            "dynamic_obstacles.maximum_height_above_surface": profile["obstacle_max_height"],
        })
    if bridge is not None:
        bridge.update({"planning_radius": radius, "robot_ground_offset": height,
                       "sensor_offset_x": profile["sensor_offset_x"],
                       "sensor_offset_y": profile["sensor_offset_y"]})
    if far is not None:
        far.update({"native_path_clearance": radius, "vehicle_height": height,
                    "robot_dim": radius * 2.0,
                    "util/terrain_free_Z": profile["obstacle_height"],
                    "odom_sensor_offset_x": profile["sensor_offset_x"],
                    "odom_sensor_offset_y": profile["sensor_offset_y"]})


def wheeled_terrain_parameters(xml_filename, profile):
    """Reuse terrain filtering constants but replace every mounting height."""
    parameters = {}
    for element in ET.parse(xml_filename).findall(".//node/param"):
        value = element.attrib["value"]
        if value.startswith("$(var "):
            parameters[element.attrib["name"]] = value == "$(var considerDrop)"
        elif value.lower() in ("true", "false"):
            parameters[element.attrib["name"]] = value.lower() == "true"
        else:
            try:
                parameters[element.attrib["name"]] = int(value)
            except ValueError:
                parameters[element.attrib["name"]] = float(value)
    parameters.update({
        "vehicleHeight": profile["robot_ground_offset"],
        "maxElevBelowVeh": -(profile["robot_ground_offset"] + profile["ground_height_tolerance"]),
        "minRelZ": profile["terrain_min_rel_z"],
        "maxRelZ": profile["terrain_max_rel_z"],
        "dropHeightThre": profile["max_step_height"],
        "dropObstacleHeight": profile["obstacle_height"] + 0.10,
    })
    # Reuse the exact adapter prism in the aligned LiDAR-origin frame. Historical
    # terrain returns need the same filter after map-frame voxel averaging.
    # Planning inflation and the separate frozen surface mask do not enlarge it.
    body = wheeled_self_filter_parameters(profile)
    parameters["self_filter.enabled"] = body["filter_box_enabled"]
    if body["filter_box_enabled"]:
        for axis in "xyz":
            for side in ("min", "max"):
                parameters[f"self_filter.{axis}_{side}"] = body[f"{axis}_filter_{side}"]
        parameters["self_filter.max_pose_skew_sec"] = .02
        parameters["self_filter.max_source_age_sec"] = .25
    return parameters


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config")
    parser.add_argument("--enable-motion", default="false")
    parser.add_argument("--bridge-dry-run", default="true")
    args = parser.parse_args()
    try:
        result = load_wheeled_profile(args.config, args.enable_motion, args.bridge_dry_run)
    except (ValueError, OSError, yaml.YAMLError) as error:
        parser.exit(2, str(error) + "\n")
    print(json.dumps(result, ensure_ascii=False, indent=2))
