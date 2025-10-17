#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
// #include <moveit_msgs/msg/robot_trajectory.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <Eigen/Geometry>
#include <random>
#include <fstream>
#include <chrono>
#include <cmath>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <tf2_eigen/tf2_eigen.hpp>


// ========== Parameters ==========
const std::string PLANNING_GROUP = "arm";
const std::string EE_LINK = "arm0_tool0";
const std::string BASE_FRAME = "arm0_base_link";

const std::string PLANNER_ID = "RRTConnect";

const double IK_TIMEOUT = 0.2;             // seconds
const unsigned int IK_ATTEMPTS = 5;

const double POSITION_TOLERANCE = 0.001;   // meters
const double ORIENTATION_TOLERANCE = 0.01; // radians
const double PLANNING_TIME = 5.0;          // seconds

const double BOX_X_MIN = 0.1, BOX_X_MAX = 0.7;
const double BOX_Y_MIN = -0.3, BOX_Y_MAX = 0.3;
const double BOX_Z_MIN = 0.0, BOX_Z_MAX = 0.6;

const int NUM_VALID_POSES = 10;
const bool EXECUTE_MOTION = false;
const std::string RVIZ_VISUAL_TOOLS_FRAME = "body"; // Base frame of the URDF

const std::string CSV_OUTPUT_PATH = "/tmp/planner_metrics.csv";
const double EXEC_TO_VIZ_SCALE = 2.5;
// =================================

// Random pose generator
geometry_msgs::msg::Pose sampleRandomPose() {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    static std::uniform_real_distribution<> x(BOX_X_MIN, BOX_X_MAX);
    static std::uniform_real_distribution<> y(BOX_Y_MIN, BOX_Y_MAX);
    static std::uniform_real_distribution<> z(BOX_Z_MIN, BOX_Z_MAX);
    static std::uniform_real_distribution<> a(-M_PI, M_PI);

    geometry_msgs::msg::Pose pose;
    pose.position.x = x(gen);
    pose.position.y = y(gen);
    pose.position.z = z(gen);

    tf2::Quaternion q;
    q.setRPY(a(gen), a(gen), a(gen));
    pose.orientation = tf2::toMsg(q);
    return pose;
}

// Filter for IK-valid poses
std::vector<geometry_msgs::msg::Pose> sampleIKValidPoses(
    moveit::planning_interface::MoveGroupInterface &move_group, int count)
{
    std::vector<geometry_msgs::msg::Pose> valid_poses;
    int attempts = 0;

    // Get the robot model and joint group
    moveit::core::RobotModelConstPtr robot_model = move_group.getRobotModel();
    const moveit::core::JointModelGroup* joint_model_group =
        robot_model->getJointModelGroup(PLANNING_GROUP);

    // Try repeatedly to find IK-valid poses
    while (valid_poses.size() < static_cast<size_t>(count) && attempts < count * 10) {
        geometry_msgs::msg::Pose pose = sampleRandomPose();

        moveit::core::RobotStatePtr kinematic_state = move_group.getCurrentState();

        // Use the correct overload: (group, pose, tip_link, timeout)
        bool found_ik = kinematic_state->setFromIK(
            joint_model_group,
            pose,
            EE_LINK,                    // end effector link
            IK_TIMEOUT                  // timeout
        );

        if (found_ik) {
            valid_poses.push_back(pose);
        }

        ++attempts;
    }

    return valid_poses;
}

// Joint-space path length
double computeJointTrajectoryLength(const trajectory_msgs::msg::JointTrajectory &trajectory) {
    if (trajectory.points.size() < 2) return 0.0;
    double length = 0.0;
    for (size_t i = 1; i < trajectory.points.size(); ++i) {
        double dist = 0.0;
        for (size_t j = 0; j < trajectory.points[i].positions.size(); ++j) {
            double delta = trajectory.points[i].positions[j] - trajectory.points[i - 1].positions[j];
            dist += delta * delta;
        }
        length += std::sqrt(dist);
    }
    return length;
}

// Largest single-joint delta
double computeMaxJointDelta(const trajectory_msgs::msg::JointTrajectory &trajectory) {
    double max_delta = 0.0;
    for (size_t i = 1; i < trajectory.points.size(); ++i) {
        for (size_t j = 0; j < trajectory.points[i].positions.size(); ++j) {
            double delta = std::abs(trajectory.points[i].positions[j] - trajectory.points[i - 1].positions[j]);
            max_delta = std::max(max_delta, delta);
        }
    }
    return max_delta;
}

// Cartesian (position + orientation) path length
double computeCartesianPathLength(const robot_trajectory::RobotTrajectory &rt, const std::string &link_name) {
    double total = 0.0;
    for (size_t i = 1; i < rt.getWayPointCount(); ++i) {
        Eigen::Isometry3d prev = rt.getWayPoint(i - 1).getGlobalLinkTransform(link_name);
        Eigen::Isometry3d curr = rt.getWayPoint(i).getGlobalLinkTransform(link_name);
        Eigen::Vector3d dp = curr.translation() - prev.translation();
        Eigen::AngleAxisd dR(prev.linear().inverse() * curr.linear());
        total += dp.norm() + std::abs(dR.angle());
    }
    return total;
}

// Final pose error between requested and actual (xyz + rpy)
std::tuple<double, double, double, double, double, double>
computeFinalPoseError(const geometry_msgs::msg::Pose &target, const geometry_msgs::msg::Pose &actual) {
    Eigen::Isometry3d T_target = tf2::transformToEigen(tf2::toMsg(tf2::Transform(
        tf2::Quaternion(target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w),
        tf2::Vector3(target.position.x, target.position.y, target.position.z))));

    Eigen::Isometry3d T_actual = tf2::transformToEigen(tf2::toMsg(tf2::Transform(
        tf2::Quaternion(actual.orientation.x, actual.orientation.y, actual.orientation.z, actual.orientation.w),
        tf2::Vector3(actual.position.x, actual.position.y, actual.position.z))));

    Eigen::Isometry3d T_error = T_target.inverse() * T_actual;
    Eigen::Vector3d dp = T_error.translation();
    Eigen::Vector3d rpy = T_error.rotation().eulerAngles(0, 1, 2);

    return {dp.x(), dp.y(), dp.z(), rpy.x(), rpy.y(), rpy.z()};
}

Eigen::Isometry3d getRvtToBaseHtm(moveit::core::RobotStatePtr& state){

    const Eigen::Isometry3d T_w_rvt = state->getGlobalLinkTransform(RVIZ_VISUAL_TOOLS_FRAME);
    const Eigen::Isometry3d T_w_base = state->getGlobalLinkTransform(BASE_FRAME);
    const Eigen::Isometry3d T_rvt_base = T_w_rvt.inverse() * T_w_base;
    
    return T_rvt_base;
}

void publishPose(const rviz_visual_tools::RvizVisualToolsPtr& rviz_visual_tools, const Eigen::Isometry3d& T_rvt_base, const geometry_msgs::msg::Pose& pose){

    Eigen::Isometry3d isometry3d;
    tf2::fromMsg(pose, isometry3d); // Convert to Isometry3d
    Eigen::Isometry3d pose_in_rvt = T_rvt_base *  isometry3d;
    geometry_msgs::msg::Pose pose_in_rvt_msg = tf2::toMsg(pose_in_rvt);
    rviz_visual_tools->publishAxis(pose_in_rvt_msg, rviz_visual_tools::Scales::MEDIUM);
    rviz_visual_tools->trigger();

}

void publishSamplingBox(const rviz_visual_tools::RvizVisualToolsPtr& rviz_visual_tools, const Eigen::Isometry3d& T_rvt_base){

    // Compute the box pose
    Eigen::Isometry3d box_pose = Eigen::Isometry3d::Identity();
    box_pose.translation() = Eigen::Vector3d(
        (BOX_X_MIN + BOX_X_MAX) / 2.0,
        (BOX_Y_MIN + BOX_Y_MAX) / 2.0,
        (BOX_Z_MIN + BOX_Z_MAX) / 2.0
    );
    
    // Compute dimensions (extent)
    double box_depth  = BOX_X_MAX - BOX_X_MIN;
    double box_width  = BOX_Y_MAX - BOX_Y_MIN;
    double box_height = BOX_Z_MAX - BOX_Z_MIN;

    // Convert the box pose to RVT frame
    const Eigen::Isometry3d box_pose_in_rvt = T_rvt_base * box_pose;
    
    // Publish the box
    rviz_visual_tools->publishWireframeCuboid(
        box_pose_in_rvt,
        box_depth,
        box_width,
        box_height,
        rviz_visual_tools::GREEN, 
        "sampling_box"                   
    );

    rviz_visual_tools->trigger();

}

// Main
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    auto node = rclcpp::Node::make_shared("moveit_planner_comparison", node_options);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread([&executor]() { executor.spin(); }).detach();
    rviz_visual_tools::RvizVisualToolsPtr rviz_visual_tools_;
	rviz_visual_tools_.reset(
            new rviz_visual_tools::RvizVisualTools(BASE_FRAME, "/cca_approach_exp", node));
        rviz_visual_tools_->loadMarkerPub();
    // rviz_visual_tools_->enableBatchPublishing();
    RCLCPP_INFO(node->get_logger(), "Before initializing move group interface");
    moveit::planning_interface::MoveGroupInterface::Options move_group_options(
        PLANNING_GROUP,                  // group name
        "robot_description",             // robot description parameter name
        "/spot_moveit"                   // move_group namespace
    );
	moveit::planning_interface::MoveGroupInterface move_group(node, move_group_options);

    RCLCPP_INFO(node->get_logger(), "Declared move group");
    move_group.setEndEffectorLink(EE_LINK);
    move_group.setPoseReferenceFrame(BASE_FRAME);
    move_group.setPlannerId(PLANNER_ID);
    move_group.setPlanningTime(PLANNING_TIME);
    move_group.setGoalTolerance(POSITION_TOLERANCE);
    move_group.setGoalOrientationTolerance(ORIENTATION_TOLERANCE);
    RCLCPP_INFO(node->get_logger(), "Initialized move group");

    auto poses = sampleIKValidPoses(move_group, NUM_VALID_POSES);


    RCLCPP_INFO(node->get_logger(), "Sampled valid poses");
    std::ofstream csv(CSV_OUTPUT_PATH);
    csv << "pose_index,ik_x,ik_y,ik_z,ik_qx,ik_qy,ik_qz,ik_qw,"
        << "planning_time,trajectory_point_count,joint_length,cartesian_length,max_joint_delta,"
        << "final_dx,final_dy,final_dz,final_drx,final_dry,final_drz,success\n";

    RCLCPP_INFO(node->get_logger(), "Starting planning");

    // Capture the RVT to base frame transform to be able to publish poses correctly
    auto state = move_group.getCurrentState();
    state->updateLinkTransforms();
    const Eigen::Isometry3d T_rvt_base = getRvtToBaseHtm(state);

    // Publish the sampling box
    publishSamplingBox(rviz_visual_tools_, T_rvt_base);

    for (size_t i = 0; i < poses.size(); ++i) {
        const auto &pose = poses[i];
        move_group.setPoseTarget(pose);
        moveit::planning_interface::MoveGroupInterface::Plan plan;

        auto t0 = std::chrono::steady_clock::now();
        bool success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        auto t1 = std::chrono::steady_clock::now();
        double plan_time = std::chrono::duration<double>(t1 - t0).count();

        double joint_length = 0.0, cartesian_length = 0.0, max_delta = 0.0;
        size_t num_points = 0;
        auto final_error = std::make_tuple(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        if (success) {
            // Publish pose
            // rviz_visual_tools_->deleteAllMarkers();
            publishPose(rviz_visual_tools_, T_rvt_base, pose);

            const auto &traj = plan.trajectory_.joint_trajectory;
	    // Let move_group finish visualizing the plan
	    double exec_time = traj.points.back().time_from_start.sec +
            traj.points.back().time_from_start.nanosec * 1e-9;
	    auto viz_time = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(exec_time/EXEC_TO_VIZ_SCALE));
            rclcpp::sleep_for(viz_time);

            num_points = traj.points.size();
            joint_length = computeJointTrajectoryLength(traj);
            max_delta = computeMaxJointDelta(traj);

	    robot_trajectory::RobotTrajectory rt(move_group.getRobotModel(), PLANNING_GROUP);
            rt.setRobotTrajectoryMsg(*move_group.getCurrentState(), plan.trajectory_);
            cartesian_length = computeCartesianPathLength(rt, EE_LINK);

            geometry_msgs::msg::Pose actual = tf2::toMsg(rt.getLastWayPoint().getGlobalLinkTransform(EE_LINK));
            final_error = computeFinalPoseError(pose, actual);

            if (EXECUTE_MOTION){
                move_group.execute(plan);
	    }
        }

        auto [dx, dy, dz, drx, dry, drz] = final_error;
        csv << i << "," << pose.position.x << "," << pose.position.y << "," << pose.position.z << ","
            << pose.orientation.x << "," << pose.orientation.y << "," << pose.orientation.z << "," << pose.orientation.w << ","
            << plan_time << "," << num_points << "," << joint_length << "," << cartesian_length << "," << max_delta << ","
            << dx << "," << dy << "," << dz << "," << drx << "," << dry << "," << drz << ","
            << (success ? 1 : 0) << "\n";
    }

    csv.close();
    RCLCPP_INFO(node->get_logger(), "Done. Wrote results to %s", CSV_OUTPUT_PATH.c_str());
    rclcpp::shutdown();
    return 0;
}
