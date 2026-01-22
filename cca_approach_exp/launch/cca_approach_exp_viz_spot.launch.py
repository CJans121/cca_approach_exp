from launch import LaunchDescription
from launch.actions import GroupAction
from launch_ros.actions import SetRemap, SetParameter, PushRosNamespace, Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch
from spot_description.get_accessories import get_accessories_from_env    
import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.descriptions import ParameterValue
    
def generate_robot_description_content():
    """
    Generates the robot_description_content, which contains the robot's URDF.

    Returns:
        - robot_description_content: The robot description generated from the xacro file.
        - launch_args: Launch arguments needed to extract the robot description.
    """
    launch_args = [
        DeclareLaunchArgument('has_arm',
            description='Boolean. Include the Spot Arm.',
            choices=['True', 'False'],
            default_value='True'),
            
        DeclareLaunchArgument('has_eap',
            description='Boolean. Include the Enhanced Autonomy package (EAP)',
            choices=['True', 'False'],
            default_value='False'),

        DeclareLaunchArgument('has_eap_2',
            description='Boolean. Include the Updated Enhanced Autonomy package (EAP2)',
            choices=['True', 'False'],
            default_value='False'),

        DeclareLaunchArgument('has_rl_kit',
            description='Boolean. Include the RL Research Kit mounting set',
            choices=['True', 'False'],
            default_value='True'),

        DeclareLaunchArgument('has_realsense',
            description='Boolean. Include an arm mounted Realsense D435',
            choices=['True', 'False'],
            default_value='False'),

        DeclareLaunchArgument('has_cam_payload',
            description='Boolean. Include the CAM payload',
            choices=['True', 'False'],
            default_value='False'),

        DeclareLaunchArgument('kinematic_model',
            description='The kinematic model to use for the Spot description',
            choices=['none', 'body_assist', 'mobile_manipulation'],
            default_value='mobile_manipulation'),

        DeclareLaunchArgument('use_proprietary_meshes',
            description='Whether to use proprietary meshes',
            choices=['True', 'False'],
            default_value='False'),

        DeclareLaunchArgument(
            'proprietary_pkg',
            description='Name of the package containing proprietary meshes',
            default_value='spot_proprietary_description'),
        
        DeclareLaunchArgument(
            'proprietary_mesh_format',
            description='File extension format for proprietary mesh files',
            default_value='dae',
            choices=['dae', 'stl']
        ),
    ]

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    
    # Build the URDF from the xacro, applying specified hardware accessories.
    launch_arg_names = ['has_arm', 'has_eap', 'has_eap_2', 'has_rl_kit', 'has_realsense', 'has_cam_payload', 'kinematic_model', 'use_proprietary_meshes', 'proprietary_pkg', 'proprietary_mesh_format']
    xacro_command_args = [elem for arg_name in launch_arg_names for elem in (f' {arg_name}:=', LaunchConfiguration(arg_name))]
    xacro_path = PathJoinSubstitution([FindPackageShare('spot_description'), 'urdf', 'spot.urdf.xacro'])
    robot_description_content = ParameterValue(Command(['xacro ', xacro_path, *xacro_command_args]), value_type=str)

    return robot_description_content, launch_args


def generate_robot_description_semantic_content():
    """
    Generates the robot_description_semantic_content, which contains the SRDF (semantic robot description).
    This is typically used for defining robot groups, end-effectors, and kinematics configurations.

    Returns:
        - robot_description_semantic_content: The semantic robot description loaded from the SRDF file.
    """
    # Path to the robot SRDF file
    robot_description_semantic_path = os.path.join(
        get_package_share_directory('spot_moveit_config'),
        'config',
        'spot.srdf.xacro'
    )

    # Load the SRDF content from the file
    try:
        with open(robot_description_semantic_path, 'r') as srdf_file:
            robot_description_semantic_content = srdf_file.read()
    except FileNotFoundError:
        raise RuntimeError(f"SRDF file not found: {robot_description_semantic_path}")

    return robot_description_semantic_content

def extract_cca_ros_val_and_viz_setup_params():
    """
    Extracts cca-visualization-related parameters for the robot from the specified yaml file

    Returns:
        - cca_ros_val_and_viz_setup_params: List of parameters such as joint_states_topic, planning_group, etc. specified in the cca_<robot>_ros_viz_setup.yaml file in the cca_<robot> package
    """

    cca_ros_val_and_viz_setup_params = os.path.join(
        get_package_share_directory('cca_spot'),
        'config',
        'cca_spot_description.yaml'
        )

    return cca_ros_val_and_viz_setup_params

def generate_launch_description():

    # Launch args
    launch_args = [
        DeclareLaunchArgument('kinematic_model',
                            description='The kinematic model to use for the Spot description',
                            choices=['none', 'body_assist', 'mobile_manipulation'],
                            default_value='mobile_manipulation'),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulated time (for simulation environments)",
        )
    ]

    xacro_args = get_accessories_from_env()
    xacro_args['kinematic_model'] = LaunchConfiguration('kinematic_model')
    moveit_config_builder = MoveItConfigsBuilder("spot", package_name="spot_moveit_config")
    moveit_config_builder.robot_description(mappings=xacro_args)
    moveit_config_builder.robot_description_semantic(mappings=xacro_args)
    moveit_config = moveit_config_builder.to_moveit_configs()
    rviz_config_path = os.path.join(
        get_package_share_directory("cca_approach_exp"),
        "rviz",
        "spot_viz.rviz"
    )

    (
        robot_description_content,
        description_launch_args,
    ) = generate_robot_description_content()
    robot_description_semantic_content = generate_robot_description_semantic_content()
    cca_ros_val_and_viz_setup_params = extract_cca_ros_val_and_viz_setup_params()

    robot_description = {"robot_description": robot_description_content}
    robot_description_semantic = {
        "robot_description_semantic": robot_description_semantic_content
    }

    use_sim_time = {"use_sim_time": LaunchConfiguration("use_sim_time")}

    return LaunchDescription([
        *launch_args,
        *description_launch_args,
        GroupAction(
            actions=[
                PushRosNamespace("spot_moveit"),
                SetRemap(src='/spot_moveit/joint_states', dst='/spot_driver/joint_states'),
                SetRemap(src='/spot_moveit/robot_description', dst='/spot_driver/robot_description'),
                Node(
                    package="rviz2",
                    executable="rviz2",
                    name="spot_rviz",
                    output="screen",
                    parameters=[
                        moveit_config.robot_description,
                        moveit_config.robot_description_semantic,
                        moveit_config.robot_description_kinematics,
                    ],
                    arguments=["-d", rviz_config_path],
                ),
            ]
        ),
            # Launch cca_ros_val_and_viz node
                Node(
                    package="cca_ros_val_and_viz",
                    executable="cca_ros_val_and_viz_node",
                    name="cca_ros_val_and_viz",
                    output="screen",
                    parameters=[
                        # moveit_config.robot_description,
                        # moveit_config.robot_description_semantic,
                        # moveit_config.robot_description_kinematics,
                        robot_description,
                        robot_description_semantic,
                        cca_ros_val_and_viz_setup_params,
                        use_sim_time,
                    ],
                    remappings=[
                        ('/display_planned_path', '/spot_moveit/display_planned_path'),
                        ('/robot_description', '/spot_moveit/robot_description'),
                        ('/robot_description_semantic', '/spot_moveit/robot_description_semantic'),
                        ('/robot_description_kinematics', '/spot_moveit/robot_description_kinematics'),
                        ("/cca_ros_val_and_viz", "/spot/cca_ros_val_and_viz"),
                    ],
                ),
    ])
