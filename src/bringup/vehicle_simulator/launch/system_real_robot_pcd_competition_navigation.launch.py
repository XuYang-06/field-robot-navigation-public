"""Explicit competition PCD navigation; normal entry/defaults stay unchanged.

Use scripts/start_pcd_competition_navigation.sh for guarded real-robot startup.
The smaller circle is not a calibrated body/leg outline and may allow contact.
"""

import importlib.util
from pathlib import Path


def generate_launch_description():
    shared_path = Path(__file__).resolve().with_name(
        "system_real_robot_pcd_ground_grid_navigation.launch.py"
    )
    spec = importlib.util.spec_from_file_location("go2_pcd_shared_launch", shared_path)
    if spec is None or spec.loader is None:
        raise RuntimeError("Cannot load shared PCD navigation launch: " + str(shared_path))
    shared_launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(shared_launch)
    return shared_launch.generate_launch_description(profile_name="competition")
