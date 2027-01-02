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
import copy
import os
import xacro
    

def add_body_and_arm_group(moveit_config, xacro_args):
    """Adds the planning group of the robot spot_body_arm, Spot's body on the ground plane and its arm, to the MoveIt config in
    memory. The mobile_body_and_arm group of spot_moveit_config also has the gripper joint and ends there, and has no IK solver."""
    group = 'body_and_arm'
    srdf = xacro.process_file(os.path.join(get_package_share_directory('spot_moveit_config'), 'config', 'spot.srdf.xacro'),
                              mappings=xacro_args).toxml()
    moveit_config.robot_description_semantic['robot_description_semantic'] = srdf.replace(
        '</robot>', f'<group name="{group}"><chain base_link="base_footprint" tip_link="arm0_tool0"/></group></robot>')
    kinematics = moveit_config.robot_description_kinematics['robot_description_kinematics']
    kinematics[group] = dict(kinematics['arm'])  # KDL
    moveit_config.planning_pipelines['ompl'][group] = copy.deepcopy(moveit_config.planning_pipelines['ompl']['arm'])
    joint_limits = moveit_config.joint_limits['robot_description_planning']['joint_limits']
    for joint in ('body_x', 'body_y', 'body_or'):
        # The velocity limits are the ones of the URDF. It has no acceleration limits; these are 10 times the velocity limits, as for
        # the arm.
        joint_limits[joint] = {'has_velocity_limits': True, 'max_velocity': 0.1,
                               'has_acceleration_limits': True, 'max_acceleration': 1.0}
    for joint in ('body_x', 'body_y'):
        # The URDF has 10 m. OMPL's distance between collision checks grows with the size of the space.
        joint_limits[joint].update({'has_position_limits': True, 'min_position': -2.0, 'max_position': 2.0})


def generate_launch_description(robot='spot'):
    """robot: spot (the arm only) or spot_body_arm, for which there is a launch file that calls this one"""

    # Launch args
    launch_args = [
        DeclareLaunchArgument('kinematic_model',
                            description='The kinematic model to use for the Spot description',
                            choices=['none', 'body_assist', 'mobile_manipulation'],
                            default_value='mobile_manipulation'),
        DeclareLaunchArgument('experiment',
                              description='The experiment to run, which sets the planners that are compared',
                              choices=['pose_goal', 'gamma', 'full_sequence'],
                              default_value='pose_goal'),
        DeclareLaunchArgument('query_file',
                              description='Queries to run, each with its own start',
                              default_value=os.path.join(get_package_share_directory('cca_approach_exp'), 'queries',
                                                         f'queries_{robot}.yaml')),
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

    if robot == 'spot_body_arm':
        add_body_and_arm_group(moveit_config, {**get_accessories_from_env(), 'kinematic_model': 'mobile_manipulation'})

    # Extract the CCA ros setup parameters for the robot
    cca_spot_ros_setup = os.path.join(
        get_package_share_directory('cca_spot'),
        'config',
        'cca_spot_description.yaml'
    )

    exp_params = {name: ParameterValue(LaunchConfiguration(name), value_type=str)
                  for name in ('experiment', 'query_file', 'sample_to')}
    exp_params['robot'] = robot
    for name in ('sample_unrestricted', 'skip_star_planners'):
        exp_params[name] = ParameterValue(LaunchConfiguration(name), value_type=bool)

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
