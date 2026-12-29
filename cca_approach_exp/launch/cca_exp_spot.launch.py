# Runs cca_exp_node for the Spot arm.
#   ros2 launch cca_approach_exp cca_exp_spot.launch.py mode:=sample
#   ros2 launch cca_approach_exp cca_exp_spot.launch.py mode:=pose_goal      (E1)
#   ros2 launch cca_approach_exp cca_exp_spot.launch.py mode:=full_sequence  (E2)
#   ros2 launch cca_approach_exp cca_exp_spot.launch.py mode:=gamma          (E3)
# Optional: query_file:=..., output_dir:=..., results_tag:=...
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from moveit_configs_utils import MoveItConfigsBuilder
from spot_description.get_accessories import get_accessories_from_env


def launch_setup(context):
    xacro_args = get_accessories_from_env()
    xacro_args["kinematic_model"] = LaunchConfiguration("kinematic_model")
    builder = MoveItConfigsBuilder("spot", package_name="spot_moveit_config")
    builder.robot_description(mappings=xacro_args)
    builder.robot_description_semantic(mappings=xacro_args)
    moveit_config = builder.to_moveit_configs()

    share = get_package_share_directory("cca_approach_exp")
    cca_setup = os.path.join(get_package_share_directory("cca_spot"), "config", "cca_spot_description.yaml")

    overrides = {"exp.mode": LaunchConfiguration("mode").perform(context)}
    for name in ("query_file", "output_dir", "results_tag"):
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides["exp." + name] = value

    return [
        GroupAction(
            actions=[
                PushRosNamespace("spot_moveit"),
                SetRemap(src="/spot_moveit/joint_states", dst="/spot_driver/joint_states"),
                SetRemap(src="/spot_moveit/robot_description", dst="/spot_driver/robot_description"),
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
                        os.path.join(share, "config", "exp_spot.yaml"),
                        overrides,
                    ],
                )
            ]
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", choices=["sample", "pose_goal", "full_sequence", "gamma"]),
            DeclareLaunchArgument("query_file", default_value=""),
            DeclareLaunchArgument("output_dir", default_value=""),
            DeclareLaunchArgument("results_tag", default_value=""),
            DeclareLaunchArgument(
                "kinematic_model",
                choices=["none", "body_assist", "mobile_manipulation"],
                default_value="mobile_manipulation",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
