"""Times CCA on the five real-robot tasks (src/exp_planning_times.cpp), with cca_ros and its validation server. Offline.

Needs joint states, e.g. from spot_description's offline_state_publisher.launch.py. Writes /tmp/real_tasks_times.csv and
/tmp/real_tasks_paths.csv.

    ros2 launch cca_approach_demo exp_planning_times.launch.py
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    cca_spot_launch = os.path.join(get_package_share_directory('cca_spot'), 'launch')
    spec = importlib.util.spec_from_file_location('cca_spot_settings', os.path.join(cca_spot_launch, 'cca_spot_settings.py'))
    cca_spot_settings = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cca_spot_settings)

    robot_args = cca_spot_settings.declare_launch_args()['robot_args']
    settings = cca_spot_settings.define_robot_paths_and_settings()
    timing_node = Node(
        package='cca_approach_demo',
        executable='exp_planning_times',
        output='screen',
        parameters=[
            {'robot_description': cca_spot_settings.generate_robot_description_content(
                package_name=settings['urdf_package'], urdf_rel_path=settings['urdf_xacro_path'], launch_args=robot_args)},
            settings['cca_robot_description_path'],
        ],
        remappings=[('/cca_ros_val_and_viz', '/spot/cca_ros_val_and_viz')],
    )
    return LaunchDescription(robot_args + [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(cca_spot_launch, 'cca_spot_val_and_viz.launch.py'))),
        # The validation server crashes if a request arrives before it has loaded the robot model
        TimerAction(period=5.0, actions=[timing_node]),
        RegisterEventHandler(OnProcessExit(on_exit=[EmitEvent(event=Shutdown(reason='a process ended'))])),
    ])
