"""Publishes a fixed Kinova Gen3 joint state and TF without a robot or driver, for offline planning.

The configuration is one of the named states of the manipulator group in the SRDF of the MoveIt config package.
"""
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def launch_joint_states(context, robot_description, named_states):
    joints = named_states[LaunchConfiguration('configuration').perform(context)]
    return [
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            parameters=[robot_description, {f'zeros.{name}': value for name, value in joints.items()}],
        )
    ]


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "gen3", package_name="kinova_gen3_7dof_robotiq_2f_85_moveit_config"
    ).to_moveit_configs()

    srdf = ET.fromstring(moveit_config.robot_description_semantic['robot_description_semantic'])
    named_states = {
        state.get('name'): {joint.get('name'): float(joint.get('value')) for joint in state.findall('joint')}
        for state in srdf.findall('group_state')
        if state.get('group') == 'manipulator'
    }

    return LaunchDescription([
        DeclareLaunchArgument('configuration',
                              description='The named arm configuration to publish',
                              choices=list(named_states),
                              default_value='Home'),
        OpaqueFunction(function=launch_joint_states, args=[moveit_config.robot_description, named_states]),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='both',
            parameters=[moveit_config.robot_description],
        ),
    ])
