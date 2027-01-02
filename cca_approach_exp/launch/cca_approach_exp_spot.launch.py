from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.parameter_descriptions import ParameterValue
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
        DeclareLaunchArgument('experiment',
                              description='The experiment to run, which sets the planners that are compared',
                              choices=['pose_goal', 'gamma', 'full_sequence', 'real_tasks'],
                              default_value='pose_goal'),
        DeclareLaunchArgument('query_file',
                              description='Queries to run, each with its own start',
                              default_value=os.path.join(get_package_share_directory('cca_approach_exp'), 'queries',
                                                         'queries_spot.yaml')),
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
    ]

    xacro_args = get_accessories_from_env()
    xacro_args['kinematic_model'] = LaunchConfiguration('kinematic_model')
    moveit_config_builder = MoveItConfigsBuilder("spot", package_name="spot_moveit_config")
    moveit_config_builder.robot_description(mappings=xacro_args)
    moveit_config_builder.robot_description_semantic(mappings=xacro_args)
    moveit_config = moveit_config_builder.to_moveit_configs()

    # spot_moveit_config has no RRT entry, in which case MoveIt silently plans with RRTConnect instead. Add one with the
    # same settings as in the Kinova MoveIt config.
    ompl_config = moveit_config.planning_pipelines['ompl']
    ompl_config['planner_configs']['RRT'] = {'type': 'geometric::RRT', 'range': 0.0, 'goal_bias': 0.05}
    ompl_config['arm']['planner_configs'].append('RRT')

    # Extract the CCA ros setup parameters for the robot
    cca_spot_ros_setup = os.path.join(
        get_package_share_directory('cca_spot'),
        'config',
        'cca_spot_description.yaml'
    )

    exp_params = {name: ParameterValue(LaunchConfiguration(name), value_type=str)
                  for name in ('experiment', 'query_file', 'sample_to')}
    exp_params['sample_unrestricted'] = ParameterValue(LaunchConfiguration('sample_unrestricted'), value_type=bool)

    # RViz and the CCA validation and visualization server
    visualization = GroupAction(
        condition=IfCondition(LaunchConfiguration('rviz')),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('cca_approach_exp'), 'launch', 'cca_approach_exp_viz_spot.launch.py')),
                launch_arguments={'kinematic_model': LaunchConfiguration('kinematic_model')}.items(),
            )
        ]
    )

    return LaunchDescription([
        *launch_args,
        visualization,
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
                        moveit_config.joint_limits, # for Pilz
                        moveit_config.pilz_cartesian_limits,
                        cca_spot_ros_setup,
                        exp_params,
                    ],
                    remappings=[
                        ("/cca_ros_val_and_viz", "/spot/cca_ros_val_and_viz"),
                    ],
                )
            ]
        )
    ])
