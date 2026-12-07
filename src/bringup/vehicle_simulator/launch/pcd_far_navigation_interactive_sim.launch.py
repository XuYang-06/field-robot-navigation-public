"""FAR owns route search; reuse the isolated v17 RViz/perception/fake Sport UI."""
import importlib.util
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    filename = os.path.join(get_package_share_directory('vehicle_simulator'), 'launch',
                            'pcd_navigation_interactive_sim.launch.py')
    spec = importlib.util.spec_from_file_location('pcd_shared_simulation_launch', filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description(far_mode=True)
