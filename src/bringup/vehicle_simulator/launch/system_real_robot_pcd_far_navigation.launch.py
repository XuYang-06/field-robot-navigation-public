"""Real MID-360/Point-LIO/NDT navigation with the interactive FAR algorithm.

Use the guarded real FAR shell entry. The competition geometry matches the
FAR simulation; true motion remains disabled by default in the shared launch.
The real FAR entry defaults to 0.50 m/s; other real profiles retain their caps.
"""

import importlib.util
from pathlib import Path


def generate_launch_description():
    shared_path = Path(__file__).resolve().with_name(
        "system_real_robot_pcd_ground_grid_navigation.launch.py")
    spec = importlib.util.spec_from_file_location("go2_pcd_shared_real_far_launch", shared_path)
    if spec is None or spec.loader is None:
        raise RuntimeError("Cannot load shared PCD navigation launch: " + str(shared_path))
    shared_launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(shared_launch)
    return shared_launch.generate_launch_description(profile_name="competition", far_mode=True)
