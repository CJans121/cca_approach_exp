from launch import LaunchDescription
from launch.actions import GroupAction
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory
import os
    
def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "gen3", package_name="kinova_gen3_7dof_robotiq_2f_85_moveit_config"
    ).to_moveit_configs()

    # Extract the CCA ros setup parameters for the robot
    cca_kinova_gen3_7dof_ros_setup = os.path.join(
        get_package_share_directory('cca_kinova_gen3_7dof'),
        'config',
        'cca_kinova_gen3_7dof_description.yaml'
    )
    print(cca_kinova_gen3_7dof_ros_setup)

    return LaunchDescription([
        GroupAction(
            actions=[
                Node(
                    name="cca_approach_exp",
                    package="cca_approach_exp",
                    executable="cca_approach_exp_node",
                    output="screen",
                    parameters=[
                        moveit_config.robot_description,
                        moveit_config.robot_description_semantic,
                        moveit_config.robot_description_kinematics,
                        moveit_config.planning_pipelines,
                        cca_kinova_gen3_7dof_ros_setup,
                    ],
                    remappings=[
                        ("/cca_ros_val_and_viz", "/kinova_gen3_7dof/cca_ros_val_and_viz"),
                    ],
                )
            ]
        )
    ])
