#include "cca_approach_demo/demo_task_to_req.hpp"
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/tree_node.h>
#include <cca_ros_behavior/cca_ros_behavior.hpp>
#include <filesystem>
#include <rclcpp/rclcpp.hpp>
#include <nrg_utility_behaviors/get_current_pose.hpp>
#include <nrg_utility_behaviors/trigger_service.hpp>
#include <nrg_utility_behaviors/nrg_utility_behaviors.hpp>
#include <spot_behaviors/check_arm_stowed.hpp>
#include <spot_behaviors/walk_to_pose.hpp>
#include <spot_behaviors/get_gripper_holding_state.hpp>
#include <spot_behaviors/get_stow_state.hpp>
#include "tf2_ros/transform_listener.h"
#include <tf2_ros/buffer.h>
#include <cca_ros_behavior_util/log_req_to_file.hpp>

int main(int argc, char **argv)
{
    // Initialize ROS2 client library
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;

    BT::BehaviorTreeFactory factory;
    auto tf_buffer = std::make_shared<tf2_ros::Buffer>(std::make_shared<rclcpp::Clock>());
    auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

    // Register enums defining demo tasks
    factory.registerScriptingEnums<cca_approach_demo::DemoTask>();
    factory.registerScriptingEnums<cca_approach_demo::DemoTasks>();

    // Register nodes
    // Nodes producing task descriptions for CCA
    factory.registerNodeType<cca_approach_demo::DemoTaskToReq>("DemoTaskToReq");
    factory.registerNodeType<cca_approach_demo::DemoTasksToReqs>("DemoTasksToReqs");
    factory.registerNodeType<spot_behaviors::WalkToPose>("WalkToPose", tf_buffer);
    factory.registerNodeType<spot_behaviors::CheckArmStowed>("CheckArmStowed", nullptr);
    factory.registerNodeType<spot_behaviors::GetGripperHoldingState>("GetGripperHoldingState");
    factory.registerNodeType<spot_behaviors::GetStowState>("GetStowState");
    factory.registerNodeType<nrg_utility_behaviors::TriggerService>("TriggerService");
    factory.registerNodeType<nrg_utility_behaviors::GetCurrentPose>("GetCurrentPose");
    factory.registerNodeType<cca_ros_behavior_util::LogReqToFile>("LogReqToFile");
    factory.registerNodeType<cca_ros_behavior_util::LogReqsToFile>("LogReqsToFile");
    // Execution nodes
    factory.registerNodeType<cca_ros_behavior::CcaRosAction>("CcaRosAction", node_options); // CCA

    // Register conditions
    factory.registerSimpleCondition(
        "BooleanCondition",
        [](BT::TreeNode &node) -> BT::NodeStatus {
            bool value = false;
            if (!node.getInput("value", value)) {
                throw BT::RuntimeError("Missing required input [value]");
            }
            return value ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
        },
        BT::PortsList{
            BT::InputPort<bool>("value")
        }
    );

    // Path to xml
    std::filesystem::path source_directory = std::filesystem::path(__FILE__).parent_path();
    // std::filesystem::path xml_path = source_directory / "../tree/cca_approach_demo.xml";
    std::filesystem::path xml_path = source_directory / "../tree/cca_approach_demo_exp.xml";

    // Create and tick the tree
    auto tree = factory.createTreeFromFile(xml_path.string());
    tree.tickWhileRunning();
    rclcpp::shutdown();

    return 0;
}
