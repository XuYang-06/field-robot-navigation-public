"""Private test-only parameter override; never edits the shared installed YAML."""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    filename = os.path.join(get_package_share_directory('vehicle_simulator'),
                            'launch', 'pcd_navigation_interactive_sim.launch.py')
    spec = importlib.util.spec_from_file_location('focused_pcd_route_launch', filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    load_parameters = module._load_parameters

    def parameters(package, name, node):
        result = load_parameters(package, name, node)
        if package == 'far_planner':
            if 'PCD_ROUTE_TEST_INFLATE' in os.environ:
                result['c_detector/inflate_cells'] = int(os.environ['PCD_ROUTE_TEST_INFLATE'])
            if os.environ.get('PCD_ROUTE_TEST_DEBUG') == '1':
                result['is_debug_output'] = True
        return result

    module._load_parameters = parameters
    return module.generate_launch_description(far_mode=True)
