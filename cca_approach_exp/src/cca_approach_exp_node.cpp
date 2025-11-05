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
// Robot-dependent parameters
const std::string PLANNING_GROUP = "arm";
const std::string EE_LINK = "arm0_tool0";
const std::string BASE_FRAME = "arm0_base_link";
const std::string RVIZ_VISUAL_TOOLS_FRAME = "arm0_base_link";
const std::string MOVEIT_NAMESPACE = "/spot_moveit";
const std::string ROBOT_DESCRIPTION_TOPIC = "robot_description";

// Robot-agnostic parameters
const std::string CCA_VIZ_MARKER_ARRAY_TOPIC = "/cca_ee_cartesian_trajectory";
const std::vector<std::string> PLANNER_IDS = {"RRT", "RRTstar", "RRTConnect", "PRM", "PRMstar", "CCA_DEFAULT", "CCA_ROT", "CCA_TRANS", "CCA_SCREW"};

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

const int NUM_VALID_POSES = 5;
const double EXEC_TO_VIZ_SCALE = 2.5;
const bool EXECUTE_MOTION = false;
const size_t CCA_PARTIAL_SUCCESS_TOLERANCE = 2; // Max # of missing traj points for partial success

const std::string CSV_OUTPUT_PATH = "/tmp/planner_metrics.csv";
const std::string SUMMARY_CSV_OUTPUT_PATH = "/tmp/planner_metrics_summary.csv";
// =================================

// Struct to hold metrics for a single planning attempt
struct PlanningMetrics
{
    bool success = false;
    bool partial_success = false; // Specific to CCA, indicates traj was partially successful within CCA_PARTIAL_SUCCESS_TOLERANCE
    bool validation_failure = false; // Specific to CCA, indicates traj failed joint limits or collision checking
    double planning_time = 10000.0;
    size_t num_points = 0;
    double joint_length = 10000.0;
    double cartesian_length_pos = 10000.0;
    double cartesian_length_or = 10000.0;
    double max_joint_delta = 10000.0;
    double final_position_error = 10000.0;
    double final_orientation_error = 10000.0;
};

// Struct to hold aggregate rates across multiple poses
struct AggregateRates
{
    double success_rate = 0.0;
    double success_rate_inc_partial = 0.0; // Specific to CCA, includes partial successes
    double validation_failure_rate = 0.0; // Specific to CCA, of the fails, how many were due to validation failure
};

// Struct to hold aggregate central tendencies across multiple poses
struct AggregateCentralTendencies
{
    double avg_planning_time = 0.0;
    double median_num_points = 0.0;
    double avg_joint_length = 0.0;
    double avg_cartesian_length_pos = 0.0;
    double avg_cartesian_length_or = 0.0;
    double avg_max_joint_delta = 0.0;
    double avg_final_position_error = 0.0;
    double avg_final_orientation_error = 0.0;
};

// Struct to hold aggregate metrics across multiple poses
struct AggregateMetrics
{
    double success_rate = 0.0;
    double success_rate_inc_partial = 0.0; // Specific to CCA, includes partial successes
    double validation_failure_rate = 0.0; // Specific to CCA, of the fails, how many were due to validation failure
    double avg_planning_time = 0.0;
    double median_num_points = 0.0;
    double avg_joint_length = 0.0;
    double avg_cartesian_length_pos = 0.0;
    double avg_cartesian_length_or = 0.0;
    double avg_max_joint_delta = 0.0;
    double avg_final_position_error = 0.0;
    double avg_final_orientation_error = 0.0;
};

class CcaSpot : public cca_ros::CcaRos
{
  public:
    explicit CcaSpot(const std::string &node_name, const rclcpp::NodeOptions &node_options)
        : cca_ros::CcaRos(node_name, node_options)
    {
    }

    cca_ros::PlanningResponse run(const cca_ros::PlanningRequest &planning_request)
    {
        auto response = this->plan(planning_request);
        motion_status_ = response.status;
        return response;
    }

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
};

// Function to compute metrics from a trajectory
PlanningMetrics computeMetricsFromTrajectory(
    const moveit_msgs::msg::RobotTrajectory &robot_traj,
    double planning_time,
    const std::shared_ptr<moveit::planning_interface::MoveGroupInterface> &move_group_ptr,
    const geometry_msgs::msg::Pose &target_pose,
    const Eigen::Isometry3d &T_rvt_base)
{
    PlanningMetrics metrics;
    metrics.success = true;
    metrics.planning_time = planning_time;
    
    const auto &traj = robot_traj.joint_trajectory;
    metrics.num_points = traj.points.size();
    metrics.joint_length = motion_planning_exp_utils::computeJointTrajectoryLength(traj);
    metrics.max_joint_delta = motion_planning_exp_utils::computeMaxJointDelta(traj);

    robot_trajectory::RobotTrajectory rt(move_group_ptr->getRobotModel(), PLANNING_GROUP);
    rt.setRobotTrajectoryMsg(*move_group_ptr->getCurrentState(), robot_traj);
    auto cartesian_length = motion_planning_exp_utils::computeCartesianPathLength(rt, EE_LINK);
    metrics.cartesian_length_pos = cartesian_length.position;
    metrics.cartesian_length_or = cartesian_length.orientation;

    // Compute actual pose
    geometry_msgs::msg::Pose actual_in_rvt = tf2::toMsg(rt.getLastWayPoint().getGlobalLinkTransform(EE_LINK));
    Eigen::Isometry3d T;
    tf2::fromMsg(actual_in_rvt, T);
    auto T_actual_in_base = T_rvt_base.inverse() * T;
    geometry_msgs::msg::Pose actual = tf2::toMsg(T_actual_in_base);

    auto final_error = motion_planning_exp_utils::computePoseError(target_pose, actual);
    metrics.final_position_error = final_error.position;
    metrics.final_orientation_error = final_error.orientation;

    return metrics;
}

// Function to compute aggregate rates from all planning attempts
AggregateRates computeAggregateRates(const std::vector<PlanningMetrics> &all_metrics, size_t total_poses)
{
    AggregateRates agg;
    
    int success_count = 0;
    int success_count_inc_partial = 0;
    int validation_failure_count = 0;

    for (const auto &m : all_metrics)
    {
	if (m.success || m.partial_success){
	    ++success_count_inc_partial;
            if (m.success)
            {
                ++success_count;
            }
	} else if (m.validation_failure)
	{
	    ++validation_failure_count;
	}

    }

    if (success_count == 0)
    {
        return agg;
    }

    const double nof_failure = static_cast<double>(total_poses) - static_cast<double>(success_count_inc_partial);
    agg.success_rate = static_cast<double>(success_count) / static_cast<double>(total_poses);
    agg.success_rate_inc_partial = static_cast<double>(success_count_inc_partial) / static_cast<double>(total_poses);
    agg.validation_failure_rate = nof_failure > 0 ? static_cast<double>(validation_failure_count) / nof_failure : 0.0;

    return agg;
}

// Function to compute aggregate central tendencies
AggregateCentralTendencies computeAggregateCentralTendencies(const std::vector<PlanningMetrics> &all_metrics, size_t total_poses)
{
    AggregateCentralTendencies agg;
    
    std::vector<size_t> point_counts;
    double total_planning_time = 0.0;
    double total_joint_length = 0.0;
    double total_cartesian_pos = 0.0;
    double total_cartesian_or = 0.0;
    double total_max_delta = 0.0;
    double total_pos_error = 0.0;
    double total_or_error = 0.0;

    for (const auto &m : all_metrics)
    {
        if (!m.success)
        {
	    continue;
	}
        total_planning_time += m.planning_time;
        total_joint_length += m.joint_length;
        total_cartesian_pos += m.cartesian_length_pos;
        total_cartesian_or += m.cartesian_length_or;
        total_max_delta += m.max_joint_delta;
        total_pos_error += m.final_position_error;
        total_or_error += m.final_orientation_error;
        point_counts.push_back(m.num_points);

    }

    const double total_poses_db = static_cast<double>(total_poses);
    agg.avg_planning_time = total_planning_time / total_poses_db;
    agg.avg_joint_length = total_joint_length / total_poses_db;
    agg.avg_cartesian_length_pos = total_cartesian_pos / total_poses_db;
    agg.avg_cartesian_length_or = total_cartesian_or / total_poses_db;
    agg.avg_max_joint_delta = total_max_delta / total_poses_db;
    agg.avg_final_position_error = total_pos_error / total_poses_db;
    agg.avg_final_orientation_error = total_or_error / total_poses_db;

    // Compute median
    if (!point_counts.empty())
    {
        std::sort(point_counts.begin(), point_counts.end());
        size_t n = point_counts.size();
        if (n % 2 == 0)
            agg.median_num_points = (point_counts[n / 2 - 1] + point_counts[n / 2]) / 2.0;
        else
            agg.median_num_points = point_counts[n / 2];
    }

    return agg;
}

// Function to write the start-state row to CSV
void writeCSVStartStateRow(std::ofstream &csv,
                           const moveit::core::RobotStatePtr &start_state,
                           const std::string &planning_group)
{
    csv << "Start State";
    const moveit::core::JointModelGroup *joint_group = start_state->getJointModelGroup(planning_group);
    if (joint_group)
    {
        const std::vector<std::string> &joint_names = joint_group->getVariableNames();
        std::vector<double> joint_values;
        start_state->copyJointGroupPositions(joint_group, joint_values);

        for (size_t i = 0; i < joint_names.size(); ++i)
        {
            csv << " | " <<joint_names[i] << ": " << joint_values[i];
        }
    }
    csv << "\n";
}

// Function to write metrics header to CSV
void writeCSVHeader(std::ofstream &csv, const std::vector<std::string> &planner_names)
{
    csv << "pose_index,ik_x,ik_y,ik_z,ik_qx,ik_qy,ik_qz,ik_qw";
    
    for (const auto &name : planner_names)
    {
        csv << "," << name << "_success"
            << "," << name << "_partial_success"
            << "," << name << "_validation_failure"
            << "," << name << "_planning_time"
            << "," << name << "_trajectory_point_count"
            << "," << name << "_joint_length"
            << "," << name << "_cartesian_length_pos"
            << "," << name << "_cartesian_length_or"
            << "," << name << "_max_joint_delta"
            << "," << name << "_final_position_error"
            << "," << name << "_final_orientation_error";
    }
    csv << "\n";
}

// Function to write metrics for a single pose to CSV
void writeCSVRow(std::ofstream &csv, size_t pose_idx, const geometry_msgs::msg::Pose &pose,
                 const std::vector<PlanningMetrics> &metrics_list)
{
    csv << pose_idx << "," << pose.position.x << "," << pose.position.y << "," << pose.position.z << ","
        << pose.orientation.x << "," << pose.orientation.y << "," << pose.orientation.z << ","
        << pose.orientation.w;

    for (const auto &m : metrics_list)
    {
        csv << "," << (m.success ? 1 : 0) 
            << "," << (m.partial_success ? 1 : 0) 
            << "," << (m.validation_failure ? 1 : 0) 
            << "," << m.planning_time 
            << "," << m.num_points 
            << "," << m.joint_length
            << "," << m.cartesian_length_pos 
            << "," << m.cartesian_length_or 
            << "," << m.max_joint_delta
            << "," << m.final_position_error 
            << "," << m.final_orientation_error;
    }
    csv << "\n";
}

// Function to write aggregate metrics to CSV
void writeCSVAggregates(std::ofstream &csv, const std::vector<AggregateMetrics> &agg_list)
{
    csv << "AGGREGATES,,,,,,,";
    
    for (size_t i = 0; i < agg_list.size(); ++i)
    {
        const auto &agg = agg_list[i];
        csv << "," << agg.success_rate 
            << "," << agg.success_rate_inc_partial
            << "," << agg.validation_failure_rate
            << "," << agg.avg_planning_time 
            << "," << agg.median_num_points
            << "," << agg.avg_joint_length 
            << "," << agg.avg_cartesian_length_pos
            << "," << agg.avg_cartesian_length_or 
            << "," << agg.avg_max_joint_delta
            << "," << agg.avg_final_position_error 
            << "," << agg.avg_final_orientation_error;
    }
    csv << "\n";
}

// Function to write aggregate summary to CSV
void writeAggregateSummary(std::ofstream &csv, const std::vector<AggregateMetrics> &agg_list,
                             const std::vector<std::string> &planner_names)
{
    csv << "planner,success_rate,success_rate_inc_partial,validation_failure_rate,avg_planning_time,median_num_points,avg_joint_length,avg_cartesian_length_pos,"
           "avg_cartesian_length_or,avg_max_joint_delta,avg_final_position_error,avg_final_orientation_error\n";
    for (size_t i = 0; i < agg_list.size(); ++i)
    {
        const auto &agg = agg_list[i];
        csv << planner_names[i] << ","
            << agg.success_rate << ","
            << agg.success_rate_inc_partial << ","
            << agg.validation_failure_rate << ","
            << agg.avg_planning_time << ","
            << agg.median_num_points << ","
            << agg.avg_joint_length << ","
            << agg.avg_cartesian_length_pos << ","
            << agg.avg_cartesian_length_or << ","
            << agg.avg_max_joint_delta << ","
            << agg.avg_final_position_error << ","
            << agg.avg_final_orientation_error << "\n";
    }
}

cca_ros::PlanningRequest getCcaPlanningRequestBase(const std::string& planner_id)
{
    cca_ros::PlanningRequest cca_req; // Function output
    cca_req.planner_config.ik_max_itr = 10000; // Keeping it high for Cartesian-style planning
    
    if (planner_id == "CCA_DEFAULT"){
        cca_req.task_description = cc_affordance_planner::TaskDescription(cc_affordance_planner::PlanningType::CARTESIAN_GOAL);
    }
    else {
        const double epsilon = 1e-5;
        const Eigen::Vector3d rand_axis = Eigen::Vector3d(1.0, 1.0, 1.0).normalized(); // Arbitrary axis
        const Eigen::Vector3d rand_location = Eigen::Vector3d(1.0, 1.0, 1.0); // Arbitrary location
        cca_req.task_description.motion_type = cc_affordance_planner::MotionType::APPROACH; // Cartesian planning is a special case of approach
        cca_req.task_description.vir_screw_order = affordance_util::VirtualScrewOrder::NONE; // No extra EE orientation freedom
        cca_req.task_description.affordance_info.axis = rand_axis;
        cca_req.task_description.affordance_info.location = rand_location;
        cca_req.task_description.goal.affordance = epsilon;
    
        if (planner_id == "CCA_ROT"){
            cca_req.task_description.affordance_info.type = affordance_util::ScrewType::ROTATION;
        }
        else if (planner_id == "CCA_TRANS"){
            cca_req.task_description.affordance_info.type = affordance_util::ScrewType::TRANSLATION;
            cca_req.task_description.affordance_info.location = Eigen::Vector3d::Zero(); // Doesn't matter for pure translation
        }
        else if (planner_id == "CCA_SCREW"){
            cca_req.task_description.affordance_info.type = affordance_util::ScrewType::SCREW;
            cca_req.task_description.affordance_info.pitch = epsilon;
        }
    	else {
    	    throw std::runtime_error("Unknown CCA planner ID: " + planner_id);
    	}
    }
    return cca_req;
}

// Main
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CcaSpot>("cca_approach_exp", rclcpp::NodeOptions());
    RCLCPP_INFO(node->get_logger(), "cca_approach_exp node is active");

    // Declare MoveIt parameters
    node->declare_parameter<std::string>("robot_description", "");
    node->declare_parameter<std::string>("robot_description_semantic", "");
    node->declare_parameter<std::string>("robot_description_kinematics", "");

    // Spin the node
    std::jthread spinner_thread([node]() { rclcpp::spin(node); });

    // Initialize MoveGroup config
    motion_planning_exp_utils::MoveGroupConfig move_group_config;
    move_group_config.planning_group = PLANNING_GROUP;
    move_group_config.ee_link = EE_LINK;
    move_group_config.base_frame = BASE_FRAME;
    move_group_config.ik_timeout = IK_TIMEOUT;
    move_group_config.ik_attempts = IK_ATTEMPTS;
    move_group_config.position_tolerance = POSITION_TOLERANCE;
    move_group_config.orientation_tolerance = ORIENTATION_TOLERANCE;
    move_group_config.planning_time = PLANNING_TIME;

    // Initialize sampling box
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

    // Initialize RViz visual tools
    rviz_visual_tools::RvizVisualToolsPtr rviz_visual_tools_;
    rviz_visual_tools_.reset(
        new rviz_visual_tools::RvizVisualTools(BASE_FRAME, CCA_VIZ_MARKER_ARRAY_TOPIC, node));
    rviz_visual_tools_->loadMarkerPub();

    // Initialize MoveGroup
    moveit::planning_interface::MoveGroupInterface::Options move_group_options(PLANNING_GROUP, ROBOT_DESCRIPTION_TOPIC,
                                                                                MOVEIT_NAMESPACE);
    auto move_group_ptr =
        std::make_shared<moveit::planning_interface::MoveGroupInterface>(node, move_group_options);

    move_group_ptr->setEndEffectorLink(move_group_config.ee_link);
    move_group_ptr->setPoseReferenceFrame(move_group_config.base_frame);
    move_group_ptr->setPlanningTime(move_group_config.planning_time);
    move_group_ptr->setGoalTolerance(move_group_config.position_tolerance);
    move_group_ptr->setGoalOrientationTolerance(move_group_config.orientation_tolerance);

    // Sample valid poses
    motion_planning_exp_utils::IKValidPoseSamplingInfo sampling_info;
    sampling_info.move_group_ptr = move_group_ptr;
    sampling_info.config = move_group_config;
    sampling_info.box = sampling_box;
    sampling_info.rpy_bounds = rpy_bounds;
    sampling_info.num_valid_poses = NUM_VALID_POSES;
    auto poses = motion_planning_exp_utils::sampleIKValidPoses(sampling_info);

    // Get transform for visualization
    const auto start_state = move_group_ptr->getCurrentState();
    start_state->updateLinkTransforms();
    const Eigen::Isometry3d T_rvt_base =
        motion_planning_exp_utils::getRvtToBaseHtm(start_state, RVIZ_VISUAL_TOOLS_FRAME, BASE_FRAME); // Stays fixed

    publishBox(rviz_visual_tools_, T_rvt_base, sampling_box);

    // Open CSV file and write start state and header
    std::ofstream csv(CSV_OUTPUT_PATH);
    writeCSVStartStateRow(csv, start_state, PLANNING_GROUP);
    writeCSVHeader(csv, PLANNER_IDS);

    // Storage for all metrics
    std::vector<std::vector<PlanningMetrics>> all_planner_metrics(PLANNER_IDS.size());
    for (auto &metrics_vec : all_planner_metrics)
    {
        metrics_vec.resize(poses.size());
    }

    RCLCPP_INFO(node->get_logger(), "Starting planning for %zu randomly-sampled poses with %zu planners", poses.size(),
                PLANNER_IDS.size());

    // Main planning loop
    for (size_t pose_idx = 0; pose_idx < poses.size(); ++pose_idx)
    {
        const auto &pose = poses[pose_idx];
        std::vector<PlanningMetrics> current_pose_metrics;

        // Visualize current pose
        rviz_visual_tools_->deleteAllMarkers();
        motion_planning_exp_utils::publishPose(rviz_visual_tools_, T_rvt_base, pose);

        // Test each planner
        size_t planner_idx = 0;
        for (const auto &planner_id : PLANNER_IDS)
        {
            PlanningMetrics metrics;
            bool success = false;
            bool partial_success = false;
            bool validation_failure = false;
            moveit_msgs::msg::RobotTrajectory robot_trajectory;
            double planning_time = 0.0;

            if (planner_id.starts_with("CCA"))
            {
		// Get CCA planning request depending on the CCA planner variant
		cca_ros::PlanningRequest cca_req = getCcaPlanningRequestBase(planner_id);

                // Specify the goal
                Eigen::Isometry3d canonical_pose;
                tf2::fromMsg(pose, canonical_pose);
                cca_req.task_description.goal.canonical_pose = canonical_pose.matrix();

		// Call CCA planner
                auto cca_response = node->run(cca_req);
                
                success = cca_response.result.success && 
                          cca_response.result.cca_result.trajectory_description == 
                          cc_affordance_planner::TrajectoryDescription::FULL;

                partial_success = cca_response.result.success && 
                          cca_response.result.cca_result.trajectory_description == 
                          cc_affordance_planner::TrajectoryDescription::PARTIAL && 
	        	  (static_cast<size_t>(cca_req.task_description.trajectory_density) - cca_response.result.cca_result.joint_trajectory.size()) <= CCA_PARTIAL_SUCCESS_TOLERANCE;

		validation_failure = cca_response.result.cca_result.success && !cca_response.result.success;
                
                if (success)
                {
                    rclcpp::sleep_for(std::chrono::seconds(4)); // Sleep for visualization when debugging
                    planning_time = cca_response.result.cca_result.planning_time.count() / 1e6;
                    robot_trajectory.joint_trajectory = cca_response.result.joint_trajectory.trajectory;
                }
            }
            else // MoveIt planners
            {
                // Call MoveIt planners here
                move_group_ptr->setPlannerId(planner_id);
                move_group_ptr->setPoseTarget(pose);

                moveit::planning_interface::MoveGroupInterface::Plan plan;
                success = (move_group_ptr->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

                if (success)
                {
                    // Sleep for visualization when debugging
                    const auto &traj = plan.trajectory_.joint_trajectory;
                    double exec_time =
                        traj.points.back().time_from_start.sec + traj.points.back().time_from_start.nanosec * 1e-9;
                    auto viz_time = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::duration<double>(exec_time / EXEC_TO_VIZ_SCALE));
                    rclcpp::sleep_for(viz_time);
                    
                    planning_time = plan.planning_time_;
                    robot_trajectory = plan.trajectory_;

                    if (EXECUTE_MOTION)
                    {
                        move_group_ptr->execute(plan);
                    }
                }
            }

            // Capture metrics here for all planners
            if (success)
            {
                metrics = computeMetricsFromTrajectory(robot_trajectory,
                                                       planning_time,
                                                       move_group_ptr, pose, T_rvt_base);
            }
	    // At the moment, partial success is only relevant for CCA
            else if (partial_success)
	    {
		metrics.partial_success = true;
	    }
	    // At the moment, validation failure is only relevant for CCA
      	    else if (validation_failure)
	    {
		metrics.validation_failure = true;
	    }
            
            all_planner_metrics[planner_idx][pose_idx] = metrics;
            current_pose_metrics.push_back(metrics);
            ++planner_idx;
        }

        // Write row to CSV
        writeCSVRow(csv, pose_idx, pose, current_pose_metrics);

        RCLCPP_INFO(node->get_logger(), "Completed pose %zu/%zu", pose_idx + 1, poses.size());
    }

    // Filter for common successful plans across all planners
    std::vector<std::vector<PlanningMetrics>> common_success_planner_metrics(PLANNER_IDS.size());
    size_t common_success_count = 0;
    for (size_t pose_idx = 0; pose_idx < poses.size(); ++pose_idx)
    {
        bool all_succeeded = true;
        for (const auto &planner_metrics : all_planner_metrics)
        {
            if (!planner_metrics[pose_idx].success)
            {
                all_succeeded = false;
                break;
            }
        }
        if (all_succeeded)
        {
	    ++common_success_count;

    	    for (size_t planner_idx = 0; planner_idx < PLANNER_IDS.size(); ++planner_idx)
    	    {
    	        common_success_planner_metrics[planner_idx].push_back(all_planner_metrics[planner_idx][pose_idx]);
    	    }
        }
    }

    // Compute and write aggregate metrics
    std::vector<AggregateMetrics> aggregate_metrics; // Central tendencies across all successful plans for that planner
    std::vector<AggregateMetrics> common_success_aggregate_metrics; // Central tendencies across common successful plans for that planner. Common success across all planners.
    for (size_t planner_idx = 0; planner_idx < PLANNER_IDS.size(); ++planner_idx)
    {
        auto agg_rates = computeAggregateRates(all_planner_metrics[planner_idx], poses.size());
        auto agg_central_tendencies = computeAggregateCentralTendencies(all_planner_metrics[planner_idx], poses.size());

	AggregateMetrics agg;
	agg.success_rate = agg_rates.success_rate;
	agg.success_rate_inc_partial = agg_rates.success_rate_inc_partial;
	agg.validation_failure_rate = agg_rates.validation_failure_rate;
	agg.avg_planning_time = agg_central_tendencies.avg_planning_time;
	agg.median_num_points = agg_central_tendencies.median_num_points;
	agg.avg_joint_length = agg_central_tendencies.avg_joint_length;
	agg.avg_cartesian_length_pos = agg_central_tendencies.avg_cartesian_length_pos;
	agg.avg_cartesian_length_or = agg_central_tendencies.avg_cartesian_length_or;
	agg.avg_max_joint_delta = agg_central_tendencies.avg_max_joint_delta;
	agg.avg_final_position_error = agg_central_tendencies.avg_final_position_error;
	agg.avg_final_orientation_error = agg_central_tendencies.avg_final_orientation_error;
        aggregate_metrics.push_back(agg);

        auto common_success_agg_central_tendencies = computeAggregateCentralTendencies(common_success_planner_metrics[planner_idx], common_success_count);

	AggregateMetrics common_success_agg;
	common_success_agg.success_rate = agg_rates.success_rate;
	common_success_agg.success_rate_inc_partial = agg_rates.success_rate_inc_partial;
	common_success_agg.validation_failure_rate = agg_rates.validation_failure_rate;
	common_success_agg.avg_planning_time = common_success_agg_central_tendencies.avg_planning_time;
	common_success_agg.median_num_points = common_success_agg_central_tendencies.median_num_points;
	common_success_agg.avg_joint_length = common_success_agg_central_tendencies.avg_joint_length;
	common_success_agg.avg_cartesian_length_pos = common_success_agg_central_tendencies.avg_cartesian_length_pos;
	common_success_agg.avg_cartesian_length_or = common_success_agg_central_tendencies.avg_cartesian_length_or;
	common_success_agg.avg_max_joint_delta = common_success_agg_central_tendencies.avg_max_joint_delta;
	common_success_agg.avg_final_position_error = common_success_agg_central_tendencies.avg_final_position_error;
	common_success_agg.avg_final_orientation_error = common_success_agg_central_tendencies.avg_final_orientation_error;

	common_success_aggregate_metrics.push_back(common_success_agg);

        RCLCPP_INFO(node->get_logger(), "%s - Success Rate: %.2f%%, Avg Planning Time: %.3fs",
                    PLANNER_IDS[planner_idx].c_str(), agg.success_rate * 100.0, common_success_agg.avg_planning_time);
    }

    writeCSVAggregates(csv, aggregate_metrics); // Central tendencies across all successful plans for that planner
    csv.close();
    RCLCPP_INFO(node->get_logger(), "Done. Wrote results to %s", CSV_OUTPUT_PATH.c_str());

    // Write aggregate summary to separate file
    std::ofstream summary_csv(SUMMARY_CSV_OUTPUT_PATH);
    writeCSVStartStateRow(summary_csv, start_state, PLANNING_GROUP);
    writeAggregateSummary(summary_csv, common_success_aggregate_metrics, PLANNER_IDS); // Central tendencies across common successful plans for that planner. Common success across all planners.
    summary_csv.close();
    RCLCPP_INFO(node->get_logger(), "Done. Wrote summary to %s", SUMMARY_CSV_OUTPUT_PATH.c_str());

    rclcpp::shutdown();
    return 0;
}
