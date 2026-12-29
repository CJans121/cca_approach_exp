# Runs cca_exp_node for the Kinova Gen3 7-DoF.
#   ros2 launch cca_approach_exp cca_exp_kinova.launch.py mode:=sample | pose_goal | full_sequence | gamma
# Optional: query_file:=..., output_dir:=..., results_tag:=...
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context):
    moveit_config = MoveItConfigsBuilder(
        "gen3", package_name="kinova_gen3_7dof_robotiq_2f_85_moveit_config"
    ).to_moveit_configs()

    share = get_package_share_directory("cca_approach_exp")
    cca_setup = os.path.join(
        get_package_share_directory("cca_kinova_gen3_7dof"), "config", "cca_kinova_gen3_7dof_description.yaml"
    )

    overrides = {"exp.mode": LaunchConfiguration("mode").perform(context)}
    for name in ("query_file", "output_dir", "results_tag"):
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides["exp." + name] = value

    return [
        Node(
            name="cca_exp",
            package="cca_approach_exp",
            executable="cca_exp_node",
            output="screen",
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                cca_setup,
                os.path.join(share, "config", "exp_common.yaml"),
                os.path.join(share, "config", "exp_kinova.yaml"),
                overrides,
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", choices=["sample", "pose_goal", "full_sequence", "gamma"]),
            DeclareLaunchArgument("query_file", default_value=""),
            DeclareLaunchArgument("output_dir", default_value=""),
            DeclareLaunchArgument("results_tag", default_value=""),
            OpaqueFunction(function=launch_setup),
        ]
    )
