"""Opt-in local obstacle and control continuity candidate; real motion guard unchanged."""
import importlib.util
from pathlib import Path


def generate_launch_description():
    path = Path(__file__).resolve().with_name("system_real_robot_pcd_ground_grid_navigation.launch.py")
    spec = importlib.util.spec_from_file_location("local_priority_real_base", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description(profile_name="competition", far_mode=True,
                                             optimized_mode=True, local_priority_mode=True)
