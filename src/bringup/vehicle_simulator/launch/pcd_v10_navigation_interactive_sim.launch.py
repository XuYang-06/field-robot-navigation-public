"""Frozen v10 navigation binaries with the current RViz/obstacle/kinematic UI."""
import importlib.util
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    filename = os.path.join(get_package_share_directory("vehicle_simulator"), "launch",
                            "pcd_navigation_interactive_sim.launch.py")
    spec = importlib.util.spec_from_file_location("pcd_v10_shared_simulation_launch", filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description(v10_mode=True)
