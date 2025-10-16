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

// ========== Parameters ==========
// const float REPLAN_ATTEMPTS = ;
// const float REPLAN_DELAY = ;

const float PLANNING_TIMEOUT = 5.0; // in secs
const std::string GROUP_NAME = "arm";
// const float MAX_ACCELERATION_SCALING_FACTOR = ;
// const float MAX_VELOCITY_SCALING_FACTOR = ;
// const float MAX_CARTESIAN_SPEED = ;
const std::string LINK_NAME = "arm0_tool0";
const int NUM_PLANNING_ATTEMPTS = 1;
// motion_req.request.pipeline_id = PIPELINE_ID;
// motion_req.request.planner_id = PLANNER_ID;
const std::string BASE_FRAME = "arm0_base_link";
const std::string PLANNER_ID = "RRTConnectkConfigDefault";
const std::string PIPELINE_ID = "ompl";
//

const double IK_TIMEOUT = 0.2;             // seconds
const unsigned int IK_ATTEMPTS = 5;

const double POSITION_TOLERANCE = 0.001;   // meters
const double ORIENTATION_TOLERANCE = 0.01; // radians
const double PLANNING_TIME = 5.0;          // seconds

const double BOX_X_MIN = 0.4, BOX_X_MAX = 0.8;
const double BOX_Y_MIN = -0.2, BOX_Y_MAX = 0.2;
const double BOX_Z_MIN = 0.2, BOX_Z_MAX = 0.6;

const int NUM_VALID_POSES = 10;
const bool EXECUTE_MOTION = false;

const std::string CSV_OUTPUT_PATH = "/tmp/planner_metrics.csv";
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

// Main
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("moveit_planner_comparison");

	//
    // Create the action client
    const std::string moveit_namespace = "/spot_moveit";
    const std::string motion_action_name = moveit_namespace + "/move_action";
    auto execution_action_client_ = rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(node, motion_action_name);

    // Retreive the goal info
    geometry_msgs::msg::PoseStamped::SharedPtr target_pose = retrievePortValue(target_pose);
    
    // Create the motion request
    moveit_msgs::action::MoveGroup::Goal motion_req;
    motion_req.planning_options.replan_attempts = REPLAN_ATTEMPTS;
    motion_req.planning_options.replan_delay = REPLAN_DELAY;
    motion_req.planning_options.replan = motion_req.planning_options.replan_attempts > 0;
    
    motion_req.request.allowed_planning_time = PLANNING_TIMEOUT;
    motion_req.request.group_name = GROUP_NAME;
    motion_req.request.max_acceleration_scaling_factor = MAX_ACCELERATION_SCALING_FACTOR;
    motion_req.request.max_velocity_scaling_factor = MAX_VELOCITY_SCALING_FACTOR;
    motion_req.request.max_cartesian_speed = MAX_CARTESIAN_SPEED;
    motion_req.request.cartesian_speed_end_effector_link = LINK_NAME;
    motion_req.request.num_planning_attempts = NUM_PLANNING_ATTEMPTS;
    motion_req.request.pipeline_id = PIPELINE_ID;
    motion_req.request.planner_id = PLANNER_ID;

	//
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread([&executor]() { executor.spin(); }).detach();

    RCLCPP_INFO(node->get_logger(), "Before initializing move group interface");
    moveit::planning_interface::MoveGroupInterface move_group(node, PLANNING_GROUP);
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
            const auto &traj = plan.trajectory_.joint_trajectory;
            num_points = traj.points.size();
            joint_length = computeJointTrajectoryLength(traj);
            max_delta = computeMaxJointDelta(traj);

	    robot_trajectory::RobotTrajectory rt(move_group.getRobotModel(), PLANNING_GROUP);
            rt.setRobotTrajectoryMsg(*move_group.getCurrentState(), plan.trajectory_);
            cartesian_length = computeCartesianPathLength(rt, EE_LINK);

            geometry_msgs::msg::Pose actual = tf2::toMsg(rt.getLastWayPoint().getGlobalLinkTransform(EE_LINK));
            final_error = computeFinalPoseError(pose, actual);

            if (EXECUTE_MOTION)
                move_group.execute(plan);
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
