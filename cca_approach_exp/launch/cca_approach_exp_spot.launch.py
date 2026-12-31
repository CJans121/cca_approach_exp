from launch import LaunchDescription
from launch.actions import GroupAction
from launch_ros.actions import SetRemap, SetParameter, PushRosNamespace, Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch
from spot_description.get_accessories import get_accessories_from_env    
from ament_index_python.packages import get_package_share_directory
import os
    
def generate_launch_description():

    # Launch args
    launch_args = [
        DeclareLaunchArgument('kinematic_model',
                            description='The kinematic model to use for the Spot description',
                            choices=['none', 'body_assist', 'mobile_manipulation'],
                            default_value='mobile_manipulation'),
    ]

    xacro_args = get_accessories_from_env()
    xacro_args['kinematic_model'] = LaunchConfiguration('kinematic_model')
    moveit_config_builder = MoveItConfigsBuilder("spot", package_name="spot_moveit_config")
    moveit_config_builder.robot_description(mappings=xacro_args)
    moveit_config_builder.robot_description_semantic(mappings=xacro_args)
    moveit_config = moveit_config_builder.to_moveit_configs()

    # Extract the CCA ros setup parameters for the robot
    cca_spot_ros_setup = os.path.join(
        get_package_share_directory('cca_spot'),
        'config',
        'cca_spot_description.yaml'
    )

    return LaunchDescription([
        *launch_args,
        GroupAction(
            actions=[
                PushRosNamespace("spot_moveit"),
                SetRemap(src='/spot_moveit/joint_states', dst='/spot_driver/joint_states'),
                SetRemap(src='/spot_moveit/robot_description', dst='/spot_driver/robot_description'),
                # SetParameter(name="octomap_resolution", value=0.03),
                # SetParameter(name="octomap_frame", value="spot_nav/map"),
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
                        cca_spot_ros_setup,
                    ],
                    remappings=[
                        ("/cca_ros_val_and_viz", "/spot/cca_ros_val_and_viz"),
                    ],
                )
            ]
        )
    ])
