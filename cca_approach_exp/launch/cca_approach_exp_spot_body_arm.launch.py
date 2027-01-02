"""The experiments with Spot's body and arm as one robot. Same as cca_approach_exp_spot.launch.py, with another planning group."""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    path = os.path.join(get_package_share_directory('cca_approach_exp'), 'launch', 'cca_approach_exp_spot.launch.py')
    spec = importlib.util.spec_from_file_location('cca_approach_exp_spot_launch', path)
    spot_launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(spot_launch)
    return spot_launch.generate_launch_description('spot_body_arm')
