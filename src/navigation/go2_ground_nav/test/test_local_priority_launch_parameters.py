#!/usr/bin/env python3
"""Inspect the staged opt-in launch without executing any ROS process.

Source the existing ROS overlay, then run with --source-root pointing at the
candidate source tree. --reference-archive is the pre-change source snapshot;
--project-root points at the existing optimized project. No LaunchService,
rclpy node, publisher, service call, sensor driver, or shell launcher is run.
"""

import argparse
import importlib.util
import json
import math
import os
from pathlib import Path
import tarfile
import tempfile
from unittest.mock import patch

import yaml


BASE_RELATIVE = Path("src/bringup/vehicle_simulator/launch")
BASE_NAME = "system_real_robot_pcd_ground_grid_navigation.launch.py"
ENTRY_NAME = "system_real_robot_pcd_far_navigation_local_priority.launch.py"
OLD_OPTIMIZED_NAME = "system_real_robot_pcd_far_navigation_optimized.launch.py"
PROFILE_NAME = "pcd_far_navigation_profile.py"
GUARD_NAME = "start_outdoor_ground_grid_navigation_local_priority.sh"
ORIGINAL_GUARD_NAME = "start_outdoor_ground_grid_navigation.sh"


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def load_module(path, name):
    spec = importlib.util.spec_from_file_location(name, str(path))
    require(spec is not None and spec.loader is not None, "cannot load " + str(path))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def inspect_description(description, overrides):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters

    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    actions = []
    for action in description.entities:
        if isinstance(action, OpaqueFunction):
            actions.extend(action.execute(context) or [])
        else:
            actions.append(action)

    def resolve(value):
        return perform_substitutions(context, normalize_to_list_of_substitutions(value))

    nodes = {}
    for action in actions:
        if not isinstance(action, Node):
            continue
        name = resolve(action._Node__node_name)
        require(name not in nodes, "duplicate node name: " + name)
        parameters, files = {}, []
        for entry in evaluate_parameters(context, action._Node__parameters):
            if isinstance(entry, dict):
                parameters.update(entry)
            else:
                require(name == "laserMapping", "unexpected parameter file: " + name)
                files.append(str(entry))
        nodes[name] = {
            "package": resolve(action._Node__package),
            "executable": resolve(action._Node__node_executable),
            "parameters": parameters,
            "parameter_files": files,
            "remaps": {
                perform_substitutions(context, source): perform_substitutions(context, target)
                for source, target in (action._Node__remappings or [])
            },
            "arguments": [resolve(value) for value in (action._Node__arguments or [])],
        }
    return nodes, context


def compare_nodes(before, after, allow_local_priority=False):
    require(set(before) == set(after), "node membership changed")
    for name in before:
        expected = dict(before[name])
        actual = dict(after[name])
        expected_parameters = dict(expected.pop("parameters"))
        actual_parameters = dict(actual.pop("parameters"))
        if name == "go2_grid_planner" and allow_local_priority:
            require(expected["executable"] == "go2_grid_planner", "baseline controller changed")
            require(actual.pop("executable") == "go2_grid_planner_local_priority",
                    "candidate did not select its independent planner executable")
            expected.pop("executable")
            require(actual_parameters.pop("local_priority.enabled") is True,
                    "candidate local priority is not explicitly enabled")
            for key in ("local_priority.lidar_translation", "local_priority.lidar_rotation"):
                require(key in actual_parameters, "candidate omitted calibrated parameter: " + key)
                actual_parameters.pop(key)
        require(expected == actual, "node executable, arguments, remaps or files changed: " + name)
        require(expected_parameters == actual_parameters,
                "unrelated effective parameters changed: " + name)


def verify_guard(source_root, project_root):
    original = (project_root / "scripts" / ORIGINAL_GUARD_NAME).read_text(encoding="utf-8")
    candidate = (source_root / "scripts" / GUARD_NAME).read_text(encoding="utf-8")
    old_whitelist = OLD_OPTIMIZED_NAME + ") ;;"
    require(original.count(old_whitelist) == 1, "original guard whitelist was not recognized")
    expected = original.replace(old_whitelist, OLD_OPTIMIZED_NAME + "|" + ENTRY_NAME + ") ;;", 1)
    old_ack = '"$GROUND_NAV_LAUNCH" == ' + OLD_OPTIMIZED_NAME + " ) &&"
    new_ack = ('"$GROUND_NAV_LAUNCH" == ' + OLD_OPTIMIZED_NAME + " ||\n"
               '          "$GROUND_NAV_LAUNCH" == ' + ENTRY_NAME + " ) &&")
    require(expected.count(old_ack) == 1, "original competition acknowledgement was not recognized")
    expected = expected.replace(old_ack, new_ack, 1)
    require(candidate == expected,
            "candidate guard differs beyond the new whitelist entry and competition acknowledgement")
    # Exact equality above also preserves all old publisher, process, arming,
    # DDS, sensor, overlay, shadow-mode and subscriber checks byte for byte.


def main():
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import ExecuteProcess
    from launch_ros.actions import Node

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path,
                        default=Path(__file__).resolve().parents[4])
    parser.add_argument("--reference-archive", type=Path)
    parser.add_argument("--project-root", type=Path)
    args = parser.parse_args()
    source_root = args.source_root.resolve()
    archive_path = (args.reference_archive or source_root / "current_source.tar.gz").resolve()
    installed_share = Path(get_package_share_directory("vehicle_simulator")).resolve()
    project_root = args.project_root
    if project_root is None:
        project_root = next((parent for parent in installed_share.parents
                             if (parent / "scripts" / ORIGINAL_GUARD_NAME).is_file()), None)
    require(project_root is not None, "supply --project-root for the original guarded project")
    project_root = project_root.resolve()
    reference_member = str(BASE_RELATIVE / BASE_NAME)
    with tarfile.open(archive_path) as archive:
        member = archive.extractfile(reference_member)
        require(member is not None, "reference archive omitted the original shared launch")
        reference_base = member.read()
        # Launch config inputs must not silently change underneath this static
        # construction test. They are read from the existing installed overlay.
        for filename in ("outdoor_ground_nav.yaml", "pcd_navigation_overrides.yaml",
                         "pcd_competition_overrides.yaml"):
            relative = Path("src/navigation/go2_ground_nav/config") / filename
            member = archive.extractfile(str(relative))
            require(member is not None and member.read() == (source_root / relative).read_bytes(),
                    "candidate changed a protected planner/gate profile: " + filename)

    installed_mapping_path = (Path(get_package_share_directory("point_lio_unilidar")) /
                              "config/mid360.yaml")
    mapping_document = yaml.safe_load(installed_mapping_path.read_text(encoding="utf-8"))
    mapping = mapping_document["/**"]["ros__parameters"]["mapping"]
    require(mapping.get("extrinsic_est_en", False) is False, "online extrinsics cannot be fused")
    overrides = {"start_rviz": "false", "pcd_path": str(project_root / "maps/clean_with_route.pcd")}
    forbidden = AssertionError("static launch inspection must never execute a ROS process")
    environment = {"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp", "ROS_LOCALHOST_ONLY": "1",
                   "ROS_DOMAIN_ID": "219"}
    with tempfile.TemporaryDirectory(prefix="go2_local_priority_launch_") as temporary:
        temporary_root = Path(temporary)
        original_dir, staged_dir = temporary_root / "original", temporary_root / "candidate"
        original_dir.mkdir()
        staged_dir.mkdir()
        profile = (installed_share / "launch" / PROFILE_NAME).read_bytes()
        for directory in (original_dir, staged_dir):
            (directory / PROFILE_NAME).write_bytes(profile)
        (original_dir / BASE_NAME).write_bytes(reference_base)
        (staged_dir / BASE_NAME).write_bytes((source_root / BASE_RELATIVE / BASE_NAME).read_bytes())
        (staged_dir / ENTRY_NAME).write_bytes((source_root / BASE_RELATIVE / ENTRY_NAME).read_bytes())

        with patch.dict(os.environ, environment), patch.object(Node, "execute", side_effect=forbidden), \
                patch.object(ExecuteProcess, "execute", side_effect=forbidden):
            reference = load_module(original_dir / BASE_NAME, "original_shared_launch")
            staged = load_module(staged_dir / BASE_NAME, "staged_shared_launch")
            wrapper = load_module(staged_dir / ENTRY_NAME, "staged_local_priority_launch")
            original_default, _ = inspect_description(reference.generate_launch_description(), overrides)
            staged_default, _ = inspect_description(staged.generate_launch_description(), overrides)
            compare_nodes(original_default, staged_default)
            require(staged_default["go2_grid_planner"]["executable"] == "go2_grid_planner",
                    "shared default silently enables the candidate controller")
            kwargs = {"profile_name": "competition", "far_mode": True, "optimized_mode": True}
            original_optimized, _ = inspect_description(reference.generate_launch_description(**kwargs), overrides)
            staged_optimized, _ = inspect_description(staged.generate_launch_description(**kwargs), overrides)
            compare_nodes(original_optimized, staged_optimized)
            require(staged_optimized["go2_grid_planner"]["parameters"].get("local_priority.enabled", False)
                    is False, "old optimized entry silently enables local priority")
            candidate, context = inspect_description(wrapper.generate_launch_description(), overrides)
            compare_nodes(original_optimized, candidate, allow_local_priority=True)
            planner = candidate["go2_grid_planner"]["parameters"]
            gate = candidate["go2_sport_command_gate"]["parameters"]
            require(list(planner["local_priority.lidar_translation"]) == mapping["extrinsic_T"] and
                    list(planner["local_priority.lidar_rotation"]) == mapping["extrinsic_R"],
                    "local obstacle fusion does not use the selected Point-LIO calibration")
            require(planner["control.max_speed"] == gate["max_speed"] == .8 and
                    planner["control.max_yaw_rate"] == gate["max_yaw_rate"] == 1.,
                    "candidate speed or yaw limit differs between planner and gate")
            require(gate["enable_motion"] is False and gate["expected_existing_sport_publishers"] == -1,
                    "candidate motion defaults are not closed")
            require(context.launch_configurations["enable_motion"] == "false" and
                    context.launch_configurations["use_sim_time"] == "false",
                    "real-source or closed-motion launch defaults changed")
            require(gate["publish_rate_hz"] == 50. and
                    math.isclose(planner["raw.forward_max_x"], 1.24, abs_tol=1e-9),
                    "Sport cadence or forward safety envelope changed")

            # A distinct test calibration proves this is a file-derived value,
            # rather than a hard-coded copy that happens to match today's YAML.
            calibration_share = temporary_root / "calibration_share"
            (calibration_share / "config").mkdir(parents=True)
            mapping["extrinsic_T"] = [.0123, -.0045, .0067]
            mapping["extrinsic_R"] = [0., -1., 0., 1., 0., 0., 0., 0., 1.]
            (calibration_share / "config/mid360.yaml").write_text(yaml.safe_dump(mapping_document))

            def overridden_share(package):
                return str(calibration_share) if package == "point_lio_unilidar" else \
                    get_package_share_directory(package)

            with patch("ament_index_python.packages.get_package_share_directory", side_effect=overridden_share):
                changed, _ = inspect_description(wrapper.generate_launch_description(), overrides)
            changed_planner = changed["go2_grid_planner"]["parameters"]
            require(list(changed_planner["local_priority.lidar_translation"]) == mapping["extrinsic_T"] and
                    list(changed_planner["local_priority.lidar_rotation"]) == mapping["extrinsic_R"],
                    "candidate ignored a changed Point-LIO extrinsics file")

    verify_guard(source_root, project_root)
    print(json.dumps({"passed": True, "nodes_executed": 0,
                      "original_shared_default_unchanged": True,
                      "original_optimized_default_unchanged": True,
                      "candidate_planner": "go2_grid_planner_local_priority",
                      "calibration_file": str(installed_mapping_path),
                      "all_other_effective_node_parameters_equal": True,
                      "guard_only_adds_entry_and_competition_ack": True}, indent=2))


if __name__ == "__main__":
    main()
