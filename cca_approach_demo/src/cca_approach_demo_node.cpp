#include "cca_approach_demo/get_demo_tasks.hpp"
#include <behaviortree_cpp/bt_factory.h>
#include <cca_ros_behavior/cca_ros_behavior.hpp>
#include <filesystem>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv)
{
    // Initialize ROS2 client library
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;

    BT::BehaviorTreeFactory factory;

    // Register enums defining demo tasks
    factory.registerScriptingEnums<cca_approach_demo::DemoTasks>();

    // Register nodes
    // Nodes producing task descriptions for CCA
    factory.registerNodeType<cca_approach_demo::DemoTasksToReqs>("DemoTasksToReqs");
    // Execution nodes
    factory.registerNodeType<cca_ros_behavior::CcaRosAction>("CcaRosAction", node_options); // CCA

    // Path to xml
    std::filesystem::path source_directory = std::filesystem::path(__FILE__).parent_path();
    std::filesystem::path xml_path = source_directory / "../tree/cca_approach_demo.xml";

    // Create and tick the tree
    auto tree = factory.createTreeFromFile(xml_path.string());
    tree.tickWhileRunning();
    rclcpp::shutdown();

    return 0;
}
