#include <behaviortree_cpp/bt_factory.h>
#include <nrg_manipulation_behaviors/move_hand_to_pose.hpp>
#include <geometry_msgs/msg/pose_stamped.h>

int main(int argc, char **argv)
{
    // Initialize ROS2 client library
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;

    BT::BehaviorTreeFactory factory;
    auto tf_buffer = std::make_shared<tf2_ros::Buffer>(std::make_shared<rclcpp::Clock>());
    auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

    // Register nodes
    factory.registerNodeType<nrg_manipulation_behaviors::MoveHandToPose>("MoveHandToPose");

    // Path to xml
    std::filesystem::path source_directory = std::filesystem::path(__FILE__).parent_path();
    std::filesystem::path xml_path = source_directory / "../tree/cca_approach_exp.xml";

    // Create and tick the tree
    auto tree = factory.createTreeFromFile(xml_path.string());

    auto target_pose = std::make_shared<geometry_msgs::msg::PoseStamped>();
    target_pose->header.frame_id="arm0_base_link";
    target_pose->pose.position.x = 0.6;
    target_pose->pose.position.y = 0.0;
    target_pose->pose.position.z = 0.4;
    target_pose->pose.orientation.w = 1.0;
    target_pose->pose.orientation.x = 0.0;
    target_pose->pose.orientation.y = 0.0;
    target_pose->pose.orientation.z = 0.0;

    tree.rootBlackboard()->set<std::shared_ptr<geometry_msgs::msg::PoseStamped>>("target_pose", target_pose);
    tree.tickWhileRunning();
    rclcpp::shutdown();

    return 0;
}
