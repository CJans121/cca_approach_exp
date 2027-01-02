from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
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

    exp_params = {name: ParameterValue(LaunchConfiguration(name), value_type=str)
                  for name in ('experiment', 'query_file', 'sample_to')}
    exp_params['robot'] = 'kinova'
    for name in ('sample_unrestricted', 'skip_star_planners'):
        exp_params[name] = ParameterValue(LaunchConfiguration(name), value_type=bool)

    # RViz and the CCA validation and visualization server
    visualization = GroupAction(
        condition=IfCondition(LaunchConfiguration('rviz')),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('cca_kinova_gen3_7dof'), 'launch', 'cca_kinova_gen3_7dof_val_and_viz.launch.py')),
                launch_arguments={'launch_rviz': 'true'}.items(),
            )
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('experiment',
                              description='The experiment to run, which sets the planners that are compared',
                              choices=['pose_goal', 'gamma', 'full_sequence'],
                              default_value='pose_goal'),
        DeclareLaunchArgument('query_file',
                              description='Queries to run, each with its own start',
                              default_value=os.path.join(get_package_share_directory('cca_approach_exp'), 'queries',
                                                         'queries_kinova.yaml')),
        DeclareLaunchArgument('skip_star_planners',
                              description='Leave out RRTstar and PRMstar, which always use the full planning time',
                              choices=['true', 'false'],
                              default_value='false'),
        DeclareLaunchArgument('sample_to',
                              description='If set, sample a new query file to this path instead of planning',
                              default_value=''),
        DeclareLaunchArgument('sample_unrestricted',
                              description='With sample_to: sample without the start and goal criteria, and without tasks',
                              choices=['true', 'false'],
                              default_value='false'),
        DeclareLaunchArgument('rviz',
                              description='Also open RViz and start the CCA validation and visualization server. Use false when timing planners',
                              choices=['true', 'false'],
                              default_value='true'),
        visualization,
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
                        moveit_config.joint_limits, # for Pilz
                        moveit_config.pilz_cartesian_limits,
                        cca_kinova_gen3_7dof_ros_setup,
                        exp_params,
                    ],
                    remappings=[
                        ("/cca_ros_val_and_viz", "/kinova_gen3_7dof/cca_ros_val_and_viz"),
                    ],
                )
            ]
        )
    ])
