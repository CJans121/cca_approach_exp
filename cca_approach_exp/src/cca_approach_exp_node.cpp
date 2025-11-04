#include <Eigen/Geometry>
#include <affordance_util/affordance_util.hpp>
#include <cc_affordance_planner/cc_affordance_planner.hpp>
#include <cc_affordance_planner/cc_affordance_planner_interface.hpp>
#include <cca_ros/cca_ros.hpp>
#include <cca_ros_util/cca_ros_util.hpp>
#include <chrono>
#include <cmath>
#include <fstream>
#include <motion_planning_exp_utils/motion_planning_exp_utils.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <rclcpp/rate.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <thread>

// ========== Parameters ==========
const std::string PLANNING_GROUP = "arm";
const std::string EE_LINK = "arm0_tool0";
const std::string BASE_FRAME = "arm0_base_link";

const std::string PLANNER_ID = "RRTConnect";

const double IK_TIMEOUT = 0.2; // seconds
const unsigned int IK_ATTEMPTS = 5;

const double POSITION_TOLERANCE = 0.001;   // meters
const double ORIENTATION_TOLERANCE = 0.01; // radians
const double PLANNING_TIME = 5.0;          // seconds

const double BOX_X_MIN = 0.1, BOX_X_MAX = 0.7;
const double BOX_Y_MIN = -0.3, BOX_Y_MAX = 0.3;
const double BOX_Z_MIN = 0.0, BOX_Z_MAX = 0.6;

const double BOX_ROLL_MIN = -M_PI / 4.0, BOX_ROLL_MAX = M_PI / 4.0;
const double BOX_PITCH_MIN = -M_PI / 4.0, BOX_PITCH_MAX = M_PI / 4.0;
const double BOX_YAW_MIN = -M_PI / 4.0, BOX_YAW_MAX = M_PI / 4.0;

const int NUM_VALID_POSES = 30;
const bool EXECUTE_MOTION = false;
const std::string RVIZ_VISUAL_TOOLS_FRAME = "arm0_base_link"; // Base frame of the URDF
// TODO: See if this frame as any computational effects since I changed it from
// "body" to "arm0_base_link"

const std::string CSV_OUTPUT_PATH = "/tmp/planner_metrics.csv";
const double EXEC_TO_VIZ_SCALE = 2.5;
// =================================

class CcaSpot : public cca_ros::CcaRos
{
  public:
    explicit CcaSpot(const std::string &node_name, const rclcpp::NodeOptions &node_options)
        : cca_ros::CcaRos(node_name, node_options)
    {
    }

    // Function to run the planner for a given task and/or execute that task on
    // the robot
    cca_ros::PlanningResponse run(const cca_ros::PlanningRequest &planning_request)
    {

        auto response = this->plan(planning_request);
        motion_status_ = response.status;
        // RCLCPP_INFO(this->get_logger(), "%s",
        // cca_ros_util::log_cca_planning_result(response.result).str().c_str());
        // return response.result.success;
        return response;
    }
    // // Function overload to plan multiple tasks at once
    // bool run(const std::vector<cca_ros::PlanningRequest> &planning_requests)
    // {
    //
    //     auto response = this->plan(planning_requests);
    //     motion_status_ = response.status;
    //     return response.result.success;
    // }

    // Function to block until the robot completes the planned trajectory
    void block_until_trajectory_execution()
    {
        rclcpp::Rate loop_rate(4);
        auto start_time = std::chrono::steady_clock::now();

        while (*motion_status_ != cca_ros::Status::SUCCEEDED)
        {
            if (*motion_status_ == cca_ros::Status::UNKNOWN)
            {
                RCLCPP_ERROR(this->get_logger(), "Motion was interrupted mid-execution.");
                auto current_time = std::chrono::steady_clock::now();
                if (std::chrono::duration_cast<std::chrono::seconds>(current_time - start_time).count() > 60)
                {
                    RCLCPP_ERROR(this->get_logger(), "Timeout waiting for motion to complete.");
                    return;
                }
            }
            if (!rclcpp::ok())
            {
                RCLCPP_ERROR(this->get_logger(), "Exiting due to ROS signal");
                return;
            }
            loop_rate.sleep();
        }
    }

  private:
    std::shared_ptr<cca_ros::Status> motion_status_;
    bool includes_gripper_goal_ = false;
};

// Main
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CcaSpot>("cca_approach_exp", rclcpp::NodeOptions());
    RCLCPP_INFO(node->get_logger(), "cca_approach_exp node is active");

    // Explicitly declare the expected MoveIt parameters
    node->declare_parameter<std::string>("robot_description", "");
    node->declare_parameter<std::string>("robot_description_semantic", "");
    node->declare_parameter<std::string>("robot_description_kinematics", "");

    // Spin the node so joint states can be read
    std::jthread spinner_thread([node]() { rclcpp::spin(node); });

    // Initialize variables for usage from globals
    motion_planning_exp_utils::MoveGroupConfig move_group_config;
    move_group_config.planning_group = PLANNING_GROUP;
    move_group_config.ee_link = EE_LINK;
    move_group_config.base_frame = BASE_FRAME;
    move_group_config.planner_id = PLANNER_ID;

    move_group_config.ik_timeout = IK_TIMEOUT;
    move_group_config.ik_attempts = IK_ATTEMPTS;

    move_group_config.position_tolerance = POSITION_TOLERANCE;
    move_group_config.orientation_tolerance = ORIENTATION_TOLERANCE;
    move_group_config.planning_time = PLANNING_TIME;

    motion_planning_exp_utils::Box sampling_box;
    sampling_box.x_min = BOX_X_MIN;
    sampling_box.y_min = BOX_Y_MIN;
    sampling_box.z_min = BOX_Z_MIN;
    sampling_box.x_max = BOX_X_MAX;
    sampling_box.y_max = BOX_Y_MAX;
    sampling_box.z_max = BOX_Z_MAX;

    motion_planning_exp_utils::RpyBounds rpy_bounds;
    rpy_bounds.r_min = BOX_ROLL_MIN;
    rpy_bounds.p_min = BOX_PITCH_MIN;
    rpy_bounds.y_min = BOX_YAW_MIN;
    rpy_bounds.r_max = BOX_ROLL_MAX;
    rpy_bounds.p_max = BOX_PITCH_MAX;
    rpy_bounds.y_max = BOX_YAW_MAX;

    //
    rviz_visual_tools::RvizVisualToolsPtr rviz_visual_tools_;
    rviz_visual_tools_.reset(new rviz_visual_tools::RvizVisualTools(BASE_FRAME, "/cca_ee_cartesian_trajectory", node));
    rviz_visual_tools_->loadMarkerPub();
    // rviz_visual_tools_->enableBatchPublishing();
    RCLCPP_INFO(node->get_logger(), "Before initializing move group interface");
    moveit::planning_interface::MoveGroupInterface::Options move_group_options(
        PLANNING_GROUP,      // group name
        "robot_description", // robot description parameter name
        "/spot_moveit"       // move_group namespace
    );
    // moveit::planning_interface::MoveGroupInterface move_group(node,
    // move_group_options);
    auto move_group_ptr = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node, move_group_options);
    // auto move_group = *move_group_ptr;

    RCLCPP_INFO(node->get_logger(), "Declared move group");
    move_group_ptr->setEndEffectorLink(move_group_config.ee_link);
    move_group_ptr->setPoseReferenceFrame(move_group_config.base_frame);
    move_group_ptr->setPlannerId(move_group_config.planner_id);
    move_group_ptr->setPlanningTime(move_group_config.planning_time);
    move_group_ptr->setGoalTolerance(move_group_config.position_tolerance);
    move_group_ptr->setGoalOrientationTolerance(move_group_config.orientation_tolerance);
    RCLCPP_INFO(node->get_logger(), "Initialized move group");

    motion_planning_exp_utils::IKValidPoseSamplingInfo sampling_info;
    sampling_info.move_group_ptr = move_group_ptr;
    sampling_info.config = move_group_config;
    sampling_info.box = sampling_box;
    sampling_info.rpy_bounds = rpy_bounds;
    sampling_info.num_valid_poses = NUM_VALID_POSES;
    auto poses = motion_planning_exp_utils::sampleIKValidPoses(sampling_info);

    RCLCPP_INFO(node->get_logger(), "Sampled valid poses");
    std::ofstream csv(CSV_OUTPUT_PATH);
    csv << "pose_index,ik_x,ik_y,ik_z,ik_qx,ik_qy,ik_qz,ik_qw,"
        << "success,planning_time,trajectory_point_count,joint_length,cartesian_length_pos,cartesian_length_or,max_joint_delta,final_position_error,final_orientation_error,"
        << "cca_success,cca_planning_time,cca_trajectory_point_count,cca_joint_length,cca_cartesian_length_pos,cca_cartesian_length_or,cca_max_joint_delta,cca_final_position_error,cca_final_orientation_error\n";

    // Initialize overall metrics
    double total_plan_time = 0.0, total_joint_length = 0.0, total_cartesian_length_pos = 0.0, total_cartesian_length_or = 0.0, total_max_joint_delta = 0.0, total_final_position_error = 0.0, total_final_orientation_error = 0.0;
    int success_count = 0;
    std::vector<size_t> traj_point_counts;
    
    double cca_total_plan_time = 0.0, cca_total_joint_length = 0.0, cca_total_cartesian_length_pos = 0.0, cca_total_cartesian_length_or = 0.0, cca_total_max_joint_delta = 0.0, cca_total_final_position_error = 0.0, cca_total_final_orientation_error = 0.0;
    int cca_success_count = 0;
    std::vector<size_t> cca_traj_point_counts;

    
    RCLCPP_INFO(node->get_logger(), "Starting planning");

    // Capture the RVT to base frame transform to be able to publish poses
    // correctly
    auto state = move_group_ptr->getCurrentState();
    state->updateLinkTransforms();
    const Eigen::Isometry3d T_rvt_base =
        motion_planning_exp_utils::getRvtToBaseHtm(state, RVIZ_VISUAL_TOOLS_FRAME, BASE_FRAME);

    // Publish the sampling box
    publishBox(rviz_visual_tools_, T_rvt_base, sampling_box);

    // Declare CCA planning Req
    cca_ros::PlanningRequest req;

    // Specify planning type and planner config
    req.planner_config.ik_max_itr = 100000;

    // Default-type construct
    // req.task_description =
    // cc_affordance_planner::TaskDescription(cc_affordance_planner::PlanningType::CARTESIAN_GOAL);

    // Other constructs
    req.task_description.motion_type = cc_affordance_planner::MotionType::APPROACH;
    req.task_description.vir_screw_order = affordance_util::VirtualScrewOrder::NONE;

    // Translation-type construct
    // req.task_description.affordance_info.type =
    // affordance_util::ScrewType::TRANSLATION;
    // req.task_description.affordance_info.axis =
    // Eigen::Vector3d(1.0,1.0,1.0).normalized();
    // req.task_description.affordance_info.location = Eigen::Vector3d::Zero();

    // Rotation-type construct
    req.task_description.affordance_info.type = affordance_util::ScrewType::ROTATION;
    req.task_description.affordance_info.axis = Eigen::Vector3d(1.0, 1.0, 1.0).normalized();
    req.task_description.affordance_info.location = Eigen::Vector3d(1.0, 1.0, 1.0);

    // Screw-type construct
    // req.task_description.affordance_info.type =
    // affordance_util::ScrewType::SCREW;
    // req.task_description.affordance_info.axis =
    // Eigen::Vector3d(1.0,1.0,1.0).normalized();
    // req.task_description.affordance_info.location =
    // Eigen::Vector3d(1.0,1.0,1.0); req.task_description.affordance_info.pitch =
    // 1e-5;

    req.task_description.goal.affordance = 1e-5;

    for (size_t i = 0; i < poses.size(); ++i)
    {
        const auto &pose = poses[i];
        move_group_ptr->setPoseTarget(pose);
        moveit::planning_interface::MoveGroupInterface::Plan plan;

        // auto t0 = std::chrono::steady_clock::now();
        bool success = (move_group_ptr->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        // auto t1 = std::chrono::steady_clock::now();
        // double plan_time = std::chrono::duration<double>(t1 - t0).count();
        double plan_time = plan.planning_time_;

        double joint_length = 0.0, max_delta = 0.0;
        motion_planning_exp_utils::CartesianDistance cartesian_length{0.0, 0.0};
        size_t num_points = 0;
        motion_planning_exp_utils::CartesianPoseError final_error;
        final_error.position = 10000;
        final_error.orientation = 10000;

        // Publish pose
        rviz_visual_tools_->deleteAllMarkers();
        motion_planning_exp_utils::publishPose(rviz_visual_tools_, T_rvt_base, pose);

        if (success)
        {

            const auto &traj = plan.trajectory_.joint_trajectory;
            // Let move_group finish visualizing the plan
            double exec_time =
                traj.points.back().time_from_start.sec + traj.points.back().time_from_start.nanosec * 1e-9;
            auto viz_time = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double>(exec_time / EXEC_TO_VIZ_SCALE));
            rclcpp::sleep_for(viz_time);

            num_points = traj.points.size();
            joint_length = motion_planning_exp_utils::computeJointTrajectoryLength(traj);
            max_delta = motion_planning_exp_utils::computeMaxJointDelta(traj);

            robot_trajectory::RobotTrajectory rt(move_group_ptr->getRobotModel(), PLANNING_GROUP);
            rt.setRobotTrajectoryMsg(*move_group_ptr->getCurrentState(), plan.trajectory_);
            cartesian_length = motion_planning_exp_utils::computeCartesianPathLength(rt, EE_LINK);

            // Compute actual pose
            geometry_msgs::msg::Pose actual_in_rvt = tf2::toMsg(rt.getLastWayPoint().getGlobalLinkTransform(
                EE_LINK)); // This is in the URDF base frame, i.e. the same as RVT
            // Convert to base frame
            Eigen::Isometry3d T;
            tf2::fromMsg(actual_in_rvt, T);
            auto T_actual_in_base = T_rvt_base.inverse() * T;
            geometry_msgs::msg::Pose actual = tf2::toMsg(T_actual_in_base);

            final_error = motion_planning_exp_utils::computePoseError(pose, actual);

            if (EXECUTE_MOTION)
            {
                move_group_ptr->execute(plan);
            }

	    // Compute overall metrics
            ++success_count;
            total_plan_time += plan_time;
	    total_joint_length += joint_length;
	    total_cartesian_length_pos += cartesian_length.position;
	    total_cartesian_length_or += cartesian_length.orientation;
	    total_max_joint_delta += max_delta;
	    total_final_position_error += final_error.position;
	    total_final_orientation_error += final_error.orientation;
	    traj_point_counts.push_back(num_points);
        }

        // Plan with CCA -- by converting the pose to Eigen::Matrix4d type
        Eigen::Isometry3d canonical_pose;
        tf2::fromMsg(pose, canonical_pose);
        req.task_description.goal.canonical_pose = canonical_pose.matrix();

        auto response = node->run(req);
        double cca_plan_time = 10000;
        int cca_num_points = 10000;
        double cca_joint_length = 10000;
        double cca_max_delta = 10000;
        motion_planning_exp_utils::CartesianDistance cca_cartesian_length{10000, 10000};
        motion_planning_exp_utils::CartesianPoseError cca_final_error;
        cca_final_error.position = 10000;
        cca_final_error.orientation = 10000;
        bool cca_success = response.result.cca_result.success && response.result.cca_result.trajectory_description ==
                                                                     cc_affordance_planner::TrajectoryDescription::FULL;
        if (cca_success)
        {
            cca_plan_time = response.result.cca_result.planning_time.count() / 1e6;
            cca_num_points = response.result.cca_result.joint_trajectory.size();
            cca_joint_length =
                motion_planning_exp_utils::computeJointTrajectoryLength(response.result.joint_trajectory.trajectory);
            cca_max_delta =
                motion_planning_exp_utils::computeMaxJointDelta(response.result.joint_trajectory.trajectory);

            robot_trajectory::RobotTrajectory rt(move_group_ptr->getRobotModel(), PLANNING_GROUP);
            rt.setRobotTrajectoryMsg(*move_group_ptr->getCurrentState(), response.result.joint_trajectory.trajectory);
            cca_cartesian_length = motion_planning_exp_utils::computeCartesianPathLength(rt, EE_LINK);

            // Compute actual pose
            geometry_msgs::msg::Pose actual_in_rvt = tf2::toMsg(rt.getLastWayPoint().getGlobalLinkTransform(
                EE_LINK)); // This is in the URDF base frame, i.e. the same as RVT
            // Convert to base frame
            Eigen::Isometry3d T;
            tf2::fromMsg(actual_in_rvt, T);
            auto T_actual_in_base = T_rvt_base.inverse() * T;
            geometry_msgs::msg::Pose actual = tf2::toMsg(T_actual_in_base);

            cca_final_error = motion_planning_exp_utils::computePoseError(pose, actual);

	    // Compute overall metrics
	    ++cca_success_count;
	    cca_total_plan_time += cca_plan_time;
	    cca_total_joint_length += cca_joint_length;
	    cca_total_cartesian_length_pos += cca_cartesian_length.position;
	    cca_total_cartesian_length_or += cca_cartesian_length.orientation;
	    cca_total_max_joint_delta += cca_max_delta;
	    cca_total_final_position_error += cca_final_error.position;
	    cca_total_final_orientation_error += cca_final_error.orientation;
       	    cca_traj_point_counts.push_back(cca_num_points);
        }
        // if (node->run(req))
        // {
        // RCLCPP_INFO(node->get_logger(), "Successfully called CCA action for %zu
        // pose", i); node->block_until_trajectory_execution();
        rclcpp::sleep_for(std::chrono::seconds(4)); // Sleep for visualization since we are not executing
        // }
        // else
        // {
        // RCLCPP_ERROR(node->get_logger(), "CCA action failed for %zu pose", i);
        // }

        csv << i << "," << pose.position.x << "," << pose.position.y << "," << pose.position.z << ","
            << pose.orientation.x << "," << pose.orientation.y << "," << pose.orientation.z << "," << pose.orientation.w << "," 
            << (success ? 1 : 0) << "," << plan_time << "," << num_points << "," << joint_length << "," 
	    << cartesian_length.position << "," << cartesian_length.orientation << ","
            << max_delta << "," << final_error.position << "," << final_error.orientation << ","
            << (cca_success ? 1 : 0) << "," << cca_plan_time << "," << cca_num_points << "," << cca_joint_length << "," 
	    << cca_cartesian_length.position << "," << cca_cartesian_length.orientation << "," 
            << cca_max_delta << "," << cca_final_error.position << "," << cca_final_error.orientation << "\n";
    }
 
    // Crunch overall metrics
    const double nof_poses = static_cast<double>(poses.size());
    if (success_count == 0) {
        RCLCPP_ERROR(node->get_logger(), "No successful MoveIt plans. Exiting.");
        csv.close();
        rclcpp::shutdown();
        return 1;
    }
    if (cca_success_count == 0) {
        RCLCPP_ERROR(node->get_logger(), "No successful CCA plans. Exiting.");
        csv.close();
        rclcpp::shutdown();
        return 1;
    }
    const double nof_success_count = static_cast<double>(success_count);
    const double nof_cca_success_count = static_cast<double>(cca_success_count);

    auto compute_median = [](std::vector<size_t>& v) -> double {
        if (v.empty()) return 0.0;
        std::sort(v.begin(), v.end());
        size_t n = v.size();
        if (n % 2 == 0)
            return (v[n/2 - 1] + v[n/2]) / 2.0;
        else
            return v[n/2];
    };

    // Compute averages and medians
    double success_rate = 0.0, avg_plan_time = 0.0, avg_joint_length = 0.0, avg_max_delta = 0.0;
    motion_planning_exp_utils::CartesianDistance avg_cartesian_length{0.0, 0.0};
    motion_planning_exp_utils::CartesianPoseError avg_final_error{0.0, 0.0};
    double median_traj_point_count = 0.0;
    success_rate = nof_success_count / nof_poses;
    avg_plan_time = total_plan_time / nof_success_count;
    avg_joint_length = total_joint_length / nof_success_count;
    avg_cartesian_length.position = total_cartesian_length_pos / nof_success_count;
    avg_cartesian_length.orientation = total_cartesian_length_or / nof_success_count;
    avg_max_delta = total_max_joint_delta / nof_success_count;
    avg_final_error.position = total_final_position_error / nof_success_count;
    avg_final_error.orientation = total_final_orientation_error / nof_success_count;
    median_traj_point_count = compute_median(traj_point_counts);

    double cca_success_rate = 0.0, cca_avg_plan_time = 0.0, cca_avg_joint_length = 0.0, cca_avg_max_delta = 0.0;
    motion_planning_exp_utils::CartesianDistance cca_avg_cartesian_length{0.0, 0.0};
    motion_planning_exp_utils::CartesianPoseError cca_avg_final_error{0.0, 0.0};
    double cca_median_traj_point_count = 0.0;
    cca_success_rate = nof_cca_success_count / nof_poses;
    cca_avg_plan_time = cca_total_plan_time / nof_cca_success_count;
    cca_avg_joint_length = cca_total_joint_length / nof_cca_success_count;
    cca_avg_cartesian_length.position = cca_total_cartesian_length_pos / nof_cca_success_count;
    cca_avg_cartesian_length.orientation = cca_total_cartesian_length_or / nof_cca_success_count;
    cca_avg_max_delta = cca_total_max_joint_delta / nof_cca_success_count;			
    cca_avg_final_error.position = cca_total_final_position_error / nof_cca_success_count;
    cca_avg_final_error.orientation = cca_total_final_orientation_error / nof_cca_success_count;
    cca_median_traj_point_count = compute_median(cca_traj_point_counts);

    // Write overall metrics to CSV
    csv << "AVERAGES,"
	<< ",,,,,,"
	<< success_rate << "," << avg_plan_time << "," << median_traj_point_count << "," << avg_joint_length << ","
	<< avg_cartesian_length.position << "," << avg_cartesian_length.orientation << ","
	<< avg_max_delta << "," << avg_final_error.position << "," << avg_final_error.orientation << ","
	<< cca_success_rate << "," << cca_avg_plan_time << "," << cca_median_traj_point_count << "," << cca_avg_joint_length << ","
	<< cca_avg_cartesian_length.position << "," << cca_avg_cartesian_length.orientation << ","
	<< cca_avg_max_delta << "," << cca_avg_final_error.position << "," << cca_avg_final_error.orientation << "\n";

    csv.close();
    RCLCPP_INFO(node->get_logger(), "Done. Wrote results to %s", CSV_OUTPUT_PATH.c_str());
    rclcpp::shutdown();
    return 0;
}
