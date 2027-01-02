#include <Eigen/Geometry>
#include <affordance_util/affordance_util.hpp>
#include <algorithm>
#include <cc_affordance_planner/cc_affordance_planner.hpp>
#include <cc_affordance_planner/cc_affordance_planner_interface.hpp>
#include <cca_ros/cca_ros.hpp>
#include <cca_ros_util/cca_ros_util.hpp>
#include <chrono>
#include <cmath>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <condition_variable>
#include <fstream>
#include <future>
#include <iomanip>
#include <map>
#include <mutex>
#include <optional>
#include <motion_planning_exp_utils/motion_planning_exp_utils.hpp>
#include <motion_planning_exp_utils/query_sampling.hpp>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/robot_state/cartesian_interpolator.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <rclcpp/rate.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros_cpp_util/ros_cpp_util.hpp>
#include <stdexcept>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <thread>
#include <utility>

// ========== Parameters ==========
// Robot-dependent parameters, selected with the ROS parameter robot, which the launch file sets
struct RobotSetup
{
    std::string planning_group;
    std::string cca_planning_group; // Name of the same joints in the robot's CCA config
    std::string criteria_group;     // Group that the start and goal criteria apply to
    std::string ee_link;
    std::string base_frame; // Not moved by the planning group
    std::string moveit_namespace;
    // Joints that move the body. They are left out of the joint distance and measured separately.
    std::vector<std::string> body_translation_joints, body_rotation_joints;
    // Neighboring links that are never START_SELF_CLEARANCE apart, so the criterion skips them
    std::vector<std::pair<std::string, std::string>> start_self_clearance_ignored_pairs;
    std::vector<std::string> ompl_planner_ids; // From the robot moveit_config package, ompl_planning.yaml
};
// At most 1.8 and 2.5 cm apart
const std::vector<std::pair<std::string, std::string>> SPOT_ARM_NEIGHBORS = {{"arm0_base_link", "arm0_shoulder_pitch"},
                                                                             {"arm0_base_link", "arm0_shoulder_roll"}};
// RRT is added in this package's launch file
const std::vector<std::string> SPOT_OMPL_PLANNER_IDS = {"RRT", "RRTstar", "RRTConnect", "PRM", "PRMstar"};
const std::map<std::string, RobotSetup> ROBOT_SETUPS = {
    {"spot",
     {.planning_group = "arm",
      .cca_planning_group = "arm",
      .criteria_group = "arm",
      .ee_link = "arm0_tool0",
      .base_frame = "arm0_base_link",
      .moveit_namespace = "/spot_moveit",
      .body_translation_joints = {},
      .body_rotation_joints = {},
      .start_self_clearance_ignored_pairs = SPOT_ARM_NEIGHBORS,
      .ompl_planner_ids = SPOT_OMPL_PLANNER_IDS}},
    // Spot's body on the ground plane and its arm. The planning group is defined in this package's launch file.
    {"spot_body_arm",
     {.planning_group = "body_and_arm",
      .cca_planning_group = "mobile_body_and_arm",
      .criteria_group = "arm",
      .ee_link = "arm0_tool0",
      .base_frame = "base_footprint",
      .moveit_namespace = "/spot_moveit",
      .body_translation_joints = {"body_x", "body_y"},
      .body_rotation_joints = {"body_or"},
      .start_self_clearance_ignored_pairs = SPOT_ARM_NEIGHBORS,
      .ompl_planner_ids = SPOT_OMPL_PLANNER_IDS}},
    // Kinova Gen3 7Dof
    {"kinova",
     {.planning_group = "manipulator",
      .cca_planning_group = "manipulator",
      .criteria_group = "manipulator",
      .ee_link = "end_effector_link",
      .base_frame = "base_link",
      .moveit_namespace = "",
      .body_translation_joints = {},
      .body_rotation_joints = {},
      .start_self_clearance_ignored_pairs = {},
      .ompl_planner_ids = {"RRTkConfigDefault", "RRTstarkConfigDefault", "RRTConnectkConfigDefault",
                           "PRMkConfigDefault", "PRMstarkConfigDefault"}}}};
const std::string ROBOT_DESCRIPTION_TOPIC = "robot_description";
// Set once at the start of main
std::string ROBOT;
RobotSetup ROBOT_SETUP;
std::string PLANNING_GROUP, EE_LINK, BASE_FRAME;

void setRobot(const std::string &robot)
{
    if (!ROBOT_SETUPS.contains(robot))
        throw std::runtime_error("Unknown robot: " + robot);
    ROBOT = robot;
    ROBOT_SETUP = ROBOT_SETUPS.at(robot);
    PLANNING_GROUP = ROBOT_SETUP.planning_group;
    EE_LINK = ROBOT_SETUP.ee_link;
    BASE_FRAME = ROBOT_SETUP.base_frame;
}

// CCA planner IDs are CCA_DEFAULT, CCA_ROT, CCA_TRANS and CCA_SCREW. They use loop-closure IK (LC-IK); append
// CCA_PROJECTION_SUFFIX to use the projection solver, e.g. CCA_ROT_PROJ, and then optionally an approach gamma, e.g.
// CCA_ROT_PROJ_g10.0
const std::string CCA_PROJECTION_SUFFIX = "_PROJ";
const std::string CARTESIAN_PATH_PLANNER_ID = "CartesianPath"; // MoveIt's computeCartesianPath
const std::string PILZ_LIN_PLANNER_ID = "LIN";                 // Pilz industrial motion planner, straight line

// Sampling box size centered at the tool
const double BOX_X_MIN = -0.3, BOX_X_MAX = 0.3;
const double BOX_Y_MIN = -0.3, BOX_Y_MAX = 0.3;
const double BOX_Z_MIN = -0.3, BOX_Z_MAX = 0.3;

// Approach gammas for CCA
const double DEFAULT_APPROACH_GAMMA = 1.0; // Used for planner IDs without a gamma
const std::vector<double> APPROACH_GAMMAS = {0.001, 0.01, 0.1, 1.0, 10.0, 100.0, 1000.0}; // For the gamma experiment

// Expand CCA planner IDs with gamma suffixes; pass non-CCA IDs through unchanged
std::vector<std::string> expandCcaPlannerIDsWithApproachGammas(const std::vector<std::string> &ids,
                                                               const std::vector<double> &gammas)
{
    std::vector<std::string> expanded;
    for (const auto &id : ids)
    {
        if (id.starts_with("CCA"))
        {
            for (double g : gammas)
                expanded.push_back(id + "_g" + std::to_string(g));
        }
        else
        {
            expanded.push_back(id);
        }
    }
    return expanded;
}

// Planners that each experiment compares. For full_sequence, the ones that plan the approach for CCA. skip_star_planners leaves
// out RRTstar and PRMstar, which always use the full PLANNING_TIME.
std::vector<std::string> getPlannerIds(const std::string &experiment, bool skip_star_planners)
{
    std::vector<std::string> ompl_ids;
    for (const auto &id : ROBOT_SETUP.ompl_planner_ids)
    {
        if (!skip_star_planners || !(id.starts_with("RRTstar") || id.starts_with("PRMstar")))
            ompl_ids.push_back(id);
    }
    if (experiment == "pose_goal")
    {
        std::vector<std::string> ids = {"CCA_ROT"};
        ids.insert(ids.end(), ompl_ids.begin(), ompl_ids.end());
        ids.push_back(CARTESIAN_PATH_PLANNER_ID);
        ids.push_back(PILZ_LIN_PLANNER_ID);
        return ids;
    }
    if (experiment == "gamma")
    {
        return expandCcaPlannerIDsWithApproachGammas({"CCA_ROT", "CCA_ROT" + CCA_PROJECTION_SUFFIX}, APPROACH_GAMMAS);
    }
    if (experiment == "full_sequence")
    {
        std::vector<std::string> ids = ompl_ids;
        ids.push_back(CARTESIAN_PATH_PLANNER_ID);
        ids.push_back(PILZ_LIN_PLANNER_ID);
        return ids;
    }
    throw std::runtime_error("Unknown experiment: " + experiment);
}

// Robot-agnostic parameters
// Visualization
const bool VISUALIZE = false;
const int MOVEIT_VISUALIZATION_TIME_SECS = 4; // For MoveIt-generated trajectories
const int CCA_VISUALIZATION_TIME_SECS = 4;    // For CCA-generated trajectories

const std::string CCA_VIZ_MARKER_ARRAY_TOPIC = "/cca_ros_val_and_viz";

const double POSITION_TOLERANCE = 0.001;   // meters
const double ORIENTATION_TOLERANCE = 0.01; // radians
const double PLANNING_TIME = 5.0;          // seconds

// Fraction of the velocity and acceleration limits, MoveIt's default. Pilz and MoveIt's time parameterization (OMPL,
// computeCartesianPath) put a waypoint every 0.1 s, so it sets their number of waypoints. Pilz fails if a joint would exceed
// its limits. CCA's uniform time step follows the velocity limits only.
const double VELOCITY_SCALING = 0.1;
const double ACCELERATION_SCALING = 0.1;

// Parameters for computeCartesianPath
const double CARTESIAN_PATH_EEF_STEP = 0.01;      // meters, MoveIt allows 3.5 times this in radians for rotation
const double CARTESIAN_PATH_JUMP_THRESHOLD = 0.0; // No check, MAX_JOINT_STEP is the only rule on joint jumps

const double BOX_ROLL_MIN = -M_PI / 4.0, BOX_ROLL_MAX = M_PI / 4.0;
const double BOX_PITCH_MIN = -M_PI / 4.0, BOX_PITCH_MAX = M_PI / 4.0;
const double BOX_YAW_MIN = -M_PI / 4.0, BOX_YAW_MAX = M_PI / 4.0;

// Sampling of starts and goals
const unsigned int SAMPLING_SEED = 1;
const int NUM_QUERIES = 150; // Each has its own start, with one goal and one task
const double START_JOINT_MARGIN = 0.15;                // Fraction of the joint range, from both limits
const double START_SELF_CLEARANCE = 0.03;              // meters, only link pairs that involve the arm
const double START_MANIPULABILITY_PERCENTILE = 25.0;   // Of random collision-free configurations
const int NUM_RANDOM_CONFIGS = 10000;                  // Collision-free ones to draw
const int IK_ATTEMPTS = 100;                           // IK seeds per goal
const int MAX_SAMPLES_PER_GOAL = 5000;

// Sampling of affordative tasks. The ranges span the real tasks in the paper, measured at the grasp:
//   door closing    30 deg at 0.84 m radius, i.e. 0.44 m arc length
//   cabinet opening 60 deg at 0.49 m radius, i.e. 0.51 m arc length
//   valve turning  270 deg at 0.14 m radius, i.e. 0.66 m arc length
//   drawer closing and opening 0.23 m and 0.45 m travel
// Screws, which have no real task, are turned like the valve, by 90 to 270 deg at its radius, and advance 1 to 10 mm per turn
// (nuts to coarse lead screws).
const motion_planning_exp_utils::AffordanceRanges AFFORDANCE_RANGES = {
    .radius_min = 0.14,
    .radius_max = 0.84,
    .arc_length_min = 0.44,
    .arc_length_max = 0.66,
    .travel_min = 0.23,
    .travel_max = 0.45,
    .screw_radius = 0.14,
    .screw_angle_min = M_PI / 2.0,
    .screw_angle_max = 3.0 * M_PI / 2.0,
    .screw_lead_min = 0.001,
    .screw_lead_max = 0.01};
const int MAX_IK_SOLUTIONS = 10;       // Distinct ones per grasp to try the post-grasp motion from
const int MAX_SAMPLES_PER_TASK = 5000;

// Waypoints of CCA's approaches. About 1 cm of end-effector motion per step for the median approach, like computeCartesianPath.
const int CCA_TRAJECTORY_DENSITY = 30;
const int CCA_POST_GRASP_TRAJECTORY_DENSITY = 30; // As for the valve, the longest real task (15 to 30)
// theta_grasp of the candidate free grasps, degrees, one thread each. Every 45 deg about the affordance axis, reached in both
// directions: CCA steps theta_grasp along the approach, so theta and theta - 360 give different paths. In the order in which
// the threads start.
const std::vector<double> FREE_GRASPS = {0,   45,   -45, 90,   -90, 135,  -135, 180,
                                         -180, 225, -225, 270, -270, 315, -315};
const int CCA_LOOP_CLOSURE_IK_MAX_ITR = 200;
const int CCA_PROJECTION_IK_MAX_ITR = 10000; // Keeping it high for Cartesian-style planning
const double PATH_RESOLUTION = 0.01; // radians, max joint step when checking and measuring the path between waypoints
// Path continuity, part of the validation: no joint may change by more than this between two consecutive waypoints of the
// planner's raw output, i.e. before time parameterization. For computeCartesianPath, Pilz LIN and CCA. OMPL is exempt: its
// waypoints are joined by straight lines in joint space that are executed as planned.
const double MAX_JOINT_STEP = 1.0; // radians
const int CCA_PARTIAL_SUCCESS_TOLERANCE = 2; // Max # of missing traj points for partial success

const double SUCCESS_RATE_THRESHOLD_FOR_SUMMARY =
    0.5; // Minimum success rate for a planner to be considered in the threshold summary
// Output files, each followed by _<experiment>_<robot>.csv, or _<experiment>_unrestricted_<robot>.csv for queries without criteria
const std::string FAILURE_CAUSES_CSV_OUTPUT_PATH = "/tmp/failure_causes"; // Full sequences with Unified only
const std::string CSV_OUTPUT_PATH = "/tmp/planner_metrics"; // Detailed metrics for all planners and all poses
const std::string TRAJECTORIES_CSV_OUTPUT_PATH = "/tmp/trajectories"; // Pose goals only, of TRAJECTORY_PLANNERS
const std::vector<std::string> TRAJECTORY_PLANNERS = {"CCA_ROT", "RRTConnect"}; // Without the suffix of the Kinova planner IDs
const std::string SUMMARY_CSV_OUTPUT_PATH =
    "/tmp/planner_metrics_summary"; // Considers all planners regardless of success rate
const std::string THRESHOLD_SUMMARY_CSV_OUTPUT_PATH =
    "/tmp/planner_metrics_threshold_summary"; // Only considers planners that meet the
                                                  // SUCCESS_RATE_THRESHOLD_FOR_SUMMARY
// =================================

// Struct to hold success info for a single planning request
struct SuccessInfo
{
    bool success = false;
    bool partial_success =
        false; // Specific to CCA, indicates traj was partially successful within CCA_PARTIAL_SUCCESS_TOLERANCE
    bool validation_failure = false; // Indicates traj failed the joint jump rule, joint limits or collision checking
};

// Struct to hold metrics for a single planning attempt
struct PlanningMetrics
{
    SuccessInfo success_info;
    // none, no_path (none or incomplete), waypoint_check (check of CCA's and Pilz's waypoints, part of the planning), or from the
    // validation: joint_jump (a step above MAX_JOINT_STEP) or invalid_path (joint limits or collision)
    std::string failure = "no_path";
    bool valid_without_jump_rule = false; // Passes everything except possibly the joint jump rule
    bool jump_rule_applies = true;
    bool complete = false; // The planner returned a complete path, whether or not it is valid. The values below are for these.
    // Of the planner's raw output
    size_t raw_num_points = 0;
    double max_joint_step = 0.0; // Largest change of any single joint between two waypoints, radians
    double median_ee_step = 0.0; // Median end-effector distance between two waypoints, meters
    double planning_time = 10000.0;
    double elapsed_time = 0.0;        // Same as the planning time, but also for failed plans
    double waypoint_check_time = 0.0; // CCA and Pilz only, included in the planning time
    size_t num_points = 0;
    double joint_length = 10000.0;    // Without the joints that move the body
    double body_translation = 0.0;    // meters, along the path on the ground
    double body_rotation = 0.0;       // radians
    double cartesian_length_pos = 10000.0;
    double cartesian_length_or = 10000.0;
    double final_position_error = 10000.0;
    double final_orientation_error = 10000.0;
};

// Struct to hold aggregate rates across multiple poses
struct AggregateRates
{
    double success_rate = 0.0;
    double success_rate_inc_partial = 0.0; // Specific to CCA, includes partial successes
    double validation_failure_rate = 0.0;  // Of the fails, how many were due to validation failure
};

// Struct to hold aggregate central tendencies across multiple poses
struct AggregateCentralTendencies
{
    double avg_planning_time = 0.0;
    double median_num_points = 0.0;
    double avg_joint_length = 0.0;
    double avg_cartesian_length_pos = 0.0;
    double avg_cartesian_length_or = 0.0;
    double avg_final_position_error = 0.0;
    double avg_final_orientation_error = 0.0;
};

// Struct to hold aggregate metrics across multiple poses
struct AggregateMetrics
{
    AggregateRates rates;
    AggregateCentralTendencies central_tendencies;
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
                RCLCPP_ERROR(this->get_node()->get_logger(), "Motion was interrupted mid-execution.");
                auto current_time = std::chrono::steady_clock::now();
                if (std::chrono::duration_cast<std::chrono::seconds>(current_time - start_time).count() > 60)
                {
                    RCLCPP_ERROR(this->get_node()->get_logger(), "Timeout waiting for motion to complete.");
                    return;
                }
            }
            if (!rclcpp::ok())
            {
                RCLCPP_ERROR(this->get_node()->get_logger(), "Exiting due to ROS signal");
                return;
            }
            loop_rate.sleep();
        }
    }

  private:
    std::shared_ptr<cca_ros::Status> motion_status_;
};

// Function to create a node with the same namespace and parameters as an existing node. Used where code declares
// parameters in a way that clashes with the declarations on the main node.
rclcpp::Node::SharedPtr createNodeWithSameParameters(const rclcpp::Node::SharedPtr &node, const std::string &name,
                                                     bool automatically_declare_parameters)
{
    std::vector<rclcpp::Parameter> parameters;
    for (const auto &[param_name, value] : node->get_node_parameters_interface()->get_parameter_overrides())
    {
        parameters.emplace_back(param_name, value);
    }
    return std::make_shared<rclcpp::Node>(name, node->get_namespace(),
                                          rclcpp::NodeOptions()
                                              .use_global_arguments(false)
                                              .parameter_overrides(parameters)
                                              .automatically_declare_parameters_from_overrides(automatically_declare_parameters));
}

// The planning time of every planner runs from the planner call until the trajectory is a FollowJointTrajectory goal that
// is ready to send, including its timestamps. The trajectory that is validated and measured later is the one in that goal.

// Function to build a FollowJointTrajectory goal from a timed MoveIt trajectory
control_msgs::action::FollowJointTrajectory::Goal buildGoal(robot_trajectory::RobotTrajectory &trajectory,
                                                            const moveit::core::RobotState &start_state)
{
    trajectory.unwind(start_state); // Make continuous joints continuous along the path
    moveit_msgs::msg::RobotTrajectory trajectory_msg;
    trajectory.getRobotTrajectoryMsg(trajectory_msg);
    control_msgs::action::FollowJointTrajectory::Goal goal;
    goal.trajectory = std::move(trajectory_msg.joint_trajectory);
    return goal;
}

// Function to record the step sizes of a planner's raw output. Continuous joints must not wrap around in it.
void recordRawPath(const robot_trajectory::RobotTrajectory &raw_path, PlanningMetrics &metrics)
{
    metrics.raw_num_points = raw_path.getWayPointCount();
    metrics.max_joint_step = motion_planning_exp_utils::computeMaxJointStep(raw_path);
    metrics.median_ee_step = motion_planning_exp_utils::computeMedianStep(raw_path, EE_LINK);
}

// Function to validate the trajectory of a complete path, the same way for all planners and outside of the planning time:
// joint limits at the waypoints, collisions also between them, and joint jumps in the raw path. Updates success and failure.
// The raw path is the trajectory itself unless the planner recorded another one.
void validateTrajectory(const planning_scene::PlanningSceneConstPtr &planning_scene,
                        const moveit::core::RobotState &start_state,
                        const moveit_msgs::msg::RobotTrajectory &robot_trajectory, PlanningMetrics &metrics)
{
    robot_trajectory::RobotTrajectory rt(planning_scene->getRobotModel(), PLANNING_GROUP);
    rt.setRobotTrajectoryMsg(start_state, robot_trajectory);
    if (metrics.raw_num_points == 0)
        recordRawPath(rt, metrics);
    if (!metrics.success_info.success) // Already failed the waypoint check
        return;
    metrics.valid_without_jump_rule =
        motion_planning_exp_utils::isTrajectoryValid(planning_scene, rt, PATH_RESOLUTION);
    if (metrics.jump_rule_applies && metrics.max_joint_step > MAX_JOINT_STEP)
        metrics.failure = "joint_jump";
    else
        metrics.failure = metrics.valid_without_jump_rule ? "none" : "invalid_path";
    metrics.success_info.success = metrics.failure == "none";
    metrics.success_info.validation_failure = !metrics.success_info.success;
}

// Function to check joint limits and collisions of a single waypoint, with the same collision check as computeCartesianPath
// does at its waypoints. Updates the transforms of the state.
bool isWaypointValid(const planning_scene::PlanningSceneConstPtr &planning_scene, moveit::core::RobotState &state)
{
    state.update();
    return state.satisfiesBounds(state.getJointModelGroup(PLANNING_GROUP)) &&
           !planning_scene->isStateColliding(state, PLANNING_GROUP);
}

// Function to check each waypoint of a Pilz path. Stops at the first invalid one.
bool arePilzWaypointsValid(const planning_scene::PlanningSceneConstPtr &planning_scene,
                           const robot_trajectory::RobotTrajectory &path)
{
    moveit::core::RobotState state(path.getWayPoint(0));
    for (size_t i = 0; i < path.getWayPointCount(); ++i)
    {
        state.setVariablePositions(path.getWayPoint(i).getVariablePositions());
        if (!isWaypointValid(planning_scene, state))
        {
            return false;
        }
    }
    return true;
}

// Function to plan to a pose with a MoveIt planner in this process, including the request adapters of the pipeline, and to
// check the waypoints of Pilz, which does not check its path for collisions. A path that fails the check counts as a failure of
// the planner. Fills in success, planning time (including the check) and the trajectory.
void planWithMoveIt(const planning_pipeline::PlanningPipelinePtr &pipeline,
                    const planning_scene::PlanningSceneConstPtr &planning_scene, const std::string &planner_id,
                    const geometry_msgs::msg::Pose &pose, PlanningMetrics &metrics,
                    moveit_msgs::msg::RobotTrajectory &robot_trajectory)
{
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = BASE_FRAME;
    goal.pose = pose;

    planning_interface::MotionPlanRequest req;
    req.group_name = PLANNING_GROUP;
    req.planner_id = planner_id;
    req.num_planning_attempts = 1;
    req.allowed_planning_time = PLANNING_TIME;
    req.max_velocity_scaling_factor = VELOCITY_SCALING;
    req.max_acceleration_scaling_factor = ACCELERATION_SCALING;
    moveit::core::robotStateToRobotStateMsg(planning_scene->getCurrentState(), req.start_state);
    req.goal_constraints.push_back(
        kinematic_constraints::constructGoalConstraints(EE_LINK, goal, POSITION_TOLERANCE, ORIENTATION_TOLERANCE));

    planning_interface::MotionPlanResponse res;
    const auto start_time = std::chrono::steady_clock::now();
    const bool planned = pipeline->generatePlan(planning_scene, req, res);
    metrics.complete = planned && res.error_code_.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS &&
                       res.trajectory_ && !res.trajectory_->empty();
    metrics.success_info.success = metrics.complete;
    metrics.elapsed_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
    if (metrics.complete)
    {
        if (planner_id == PILZ_LIN_PLANNER_ID)
        {
            const auto check_start_time = std::chrono::steady_clock::now();
            metrics.success_info.success = arePilzWaypointsValid(planning_scene, *res.trajectory_);
            metrics.waypoint_check_time =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - check_start_time).count();
        }
        const auto goal_msg = buildGoal(*res.trajectory_, planning_scene->getCurrentState());
        const auto end_time = std::chrono::steady_clock::now();
        metrics.elapsed_time = std::chrono::duration<double>(end_time - start_time).count();
        if (metrics.success_info.success)
        {
            metrics.planning_time = metrics.elapsed_time;
        }
        else
        {
            metrics.failure = "waypoint_check";
        }
        robot_trajectory.joint_trajectory = goal_msg.trajectory;
        // Pilz times its paths itself, so this is its raw output. For OMPL it is the path after time parameterization, which
        // the pipeline includes; the jump rule does not apply to it.
        metrics.jump_rule_applies = planner_id == PILZ_LIN_PLANNER_ID;
    }
}

// Function to plan a straight end-effector path to a pose with MoveIt's computeCartesianPath in this process, the same way
// move_group's Cartesian path service does, and time it like the default request adapters do. Only complete paths count as
// success. Fills in success, planning time and the trajectory.
void planWithCartesianPath(const planning_scene::PlanningSceneConstPtr &planning_scene,
                           const geometry_msgs::msg::Pose &pose, PlanningMetrics &metrics,
                           moveit_msgs::msg::RobotTrajectory &robot_trajectory)
{
    moveit::core::RobotState state = planning_scene->getCurrentState();
    const auto *joint_model_group = state.getJointModelGroup(PLANNING_GROUP);
    Eigen::Isometry3d T_base_goal;
    tf2::fromMsg(pose, T_base_goal);
    const EigenSTL::vector_Isometry3d waypoints = {state.getGlobalLinkTransform(BASE_FRAME) * T_base_goal};
    const auto is_valid = [&planning_scene](moveit::core::RobotState *robot_state,
                                            const moveit::core::JointModelGroup *group, const double *joint_values) {
        robot_state->setJointGroupPositions(group, joint_values);
        robot_state->update();
        return !planning_scene->isStateColliding(*robot_state, group->getName());
    };

    std::vector<moveit::core::RobotStatePtr> path;
    const auto start_time = std::chrono::steady_clock::now();
    const double fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
        &state, joint_model_group, path, state.getLinkModel(EE_LINK), waypoints, true,
        moveit::core::MaxEEFStep(CARTESIAN_PATH_EEF_STEP),
        moveit::core::JumpThreshold(CARTESIAN_PATH_JUMP_THRESHOLD), is_valid);
    metrics.elapsed_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
    if (fraction >= 1.0 && !path.empty())
    {
        robot_trajectory::RobotTrajectory rt(planning_scene->getRobotModel(), PLANNING_GROUP);
        for (const auto &waypoint : path)
        {
            rt.addSuffixWayPoint(waypoint, 0.0);
        }
        const trajectory_processing::TimeOptimalTrajectoryGeneration time_parameterization;
        metrics.success_info.success =
            time_parameterization.computeTimeStamps(rt, VELOCITY_SCALING, ACCELERATION_SCALING);
        if (metrics.success_info.success)
        {
            const auto goal_msg = buildGoal(rt, planning_scene->getCurrentState());
            const auto end_time = std::chrono::steady_clock::now();
            metrics.planning_time = std::chrono::duration<double>(end_time - start_time).count();
            metrics.elapsed_time = metrics.planning_time;
            robot_trajectory.joint_trajectory = goal_msg.trajectory;

            robot_trajectory::RobotTrajectory raw_path(planning_scene->getRobotModel(), PLANNING_GROUP);
            for (const auto &waypoint : path)
            {
                raw_path.addSuffixWayPoint(*waypoint, 0.0);
            }
            raw_path.unwind(planning_scene->getCurrentState());
            recordRawPath(raw_path, metrics);
            metrics.complete = true;
        }
    }
}

// Function to check each waypoint of a CCA path. Stops at the first invalid one.
bool areCcaWaypointsValid(const planning_scene::PlanningSceneConstPtr &planning_scene,
                          const moveit::core::RobotState &start_state, const std::vector<std::string> &joint_names,
                          const std::vector<Eigen::VectorXd> &joint_trajectory)
{
    moveit::core::RobotState state(start_state);
    return std::all_of(joint_trajectory.begin(), joint_trajectory.end(), [&](const Eigen::VectorXd &point) {
        for (size_t i = 0; i < joint_names.size(); ++i)
        {
            state.setVariablePosition(joint_names[i], point[static_cast<Eigen::Index>(i)]);
        }
        return isWaypointValid(planning_scene, state);
    });
}

// Function to plan with CCA by calling the library directly, i.e. without the validation and visualization server, and to
// check its waypoints, which the library does not. A path that fails the check counts as a failure of the planner. Fills in
// success, partial success, planning time (including the check) and the trajectory.
void planWithCca(const planning_scene::PlanningSceneConstPtr &planning_scene,
                 const affordance_util::RobotConfig &robot_config, const moveit::core::RobotState &start_state,
                 const cca_ros::PlanningRequest &cca_req, PlanningMetrics &metrics,
                 moveit_msgs::msg::RobotTrajectory &robot_trajectory)
{
    const std::vector<std::string> &joint_names = robot_config.joint_names.robot;
    const Eigen::Index nof_joints = static_cast<Eigen::Index>(joint_names.size());

    affordance_util::RobotDescription robot_description;
    robot_description.slist = robot_config.Slist;
    robot_description.M = robot_config.M;
    robot_description.joint_states.resize(nof_joints);
    for (Eigen::Index i = 0; i < nof_joints; ++i)
    {
        robot_description.joint_states[i] = start_state.getVariablePosition(joint_names[i]);
    }

    const auto start_time = std::chrono::steady_clock::now();
    cc_affordance_planner::CcAffordancePlannerInterface planner(cca_req.planner_config);
    const cc_affordance_planner::PlannerResult result =
        planner.generate_joint_trajectory(robot_description, cca_req.task_description);
    const bool full =
        result.success && result.trajectory_description == cc_affordance_planner::TrajectoryDescription::FULL;
    // Projection can diverge to NaN and still report a full path, since comparisons with NaN never exceed its thresholds. That is no
    // path. It would also pass the joint limits and then crash the collision check.
    metrics.complete = full && std::all_of(result.joint_trajectory.begin(), result.joint_trajectory.end(),
                                           [](const Eigen::VectorXd &point) { return point.allFinite(); });
    if (metrics.complete)
    {
        const auto check_start_time = std::chrono::steady_clock::now();
        metrics.success_info.success =
            areCcaWaypointsValid(planning_scene, start_state, joint_names, result.joint_trajectory);
        metrics.waypoint_check_time =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - check_start_time).count();
    }
    // Uniform timestamps, as in cca_ros, but with the time step at which the path's largest joint step stays within the same
    // fraction of the velocity limits that the MoveIt planners use. Keeps the robot joints only; the remaining ones are the
    // secondary joints of the closed-chain model.
    Eigen::VectorXd max_velocities(nof_joints);
    for (Eigen::Index i = 0; i < nof_joints; ++i)
    {
        max_velocities[i] =
            VELOCITY_SCALING * start_state.getRobotModel()->getVariableBounds(joint_names[i]).max_velocity_;
    }
    const auto goal_msg = ros_cpp_util::follow_joint_trajectory_msg_builder(
        result.joint_trajectory, Eigen::VectorXd::Zero(nof_joints), joint_names,
        motion_planning_exp_utils::computeUniformTimeStep(result.joint_trajectory, max_velocities));
    const auto end_time = std::chrono::steady_clock::now();

    if (full && !metrics.complete)
    {
        RCLCPP_WARN(rclcpp::get_logger("cca_approach_exp"), "CCA returned a path with NaN or infinite joint values");
    }
    if (metrics.complete && !metrics.success_info.success)
    {
        metrics.failure = "waypoint_check";
    }

    // See if there was partial success
    const int planned_pts = static_cast<int>(result.joint_trajectory.size());
    const int missing = cca_req.task_description.trajectory_density - planned_pts;
    metrics.success_info.partial_success =
        result.success && result.trajectory_description == cc_affordance_planner::TrajectoryDescription::PARTIAL &&
        missing >= 0 && missing <= CCA_PARTIAL_SUCCESS_TOLERANCE;

    metrics.elapsed_time = std::chrono::duration<double>(end_time - start_time).count();
    if (metrics.success_info.success)
    {
        metrics.planning_time = metrics.elapsed_time;
    }

    robot_trajectory.joint_trajectory = goal_msg.trajectory;
}

// Function to compute metrics from a trajectory
void computeMetricsFromTrajectory(const moveit_msgs::msg::RobotTrajectory &robot_traj,
                                  const moveit::core::RobotState &start_state,
                                  const geometry_msgs::msg::Pose &target_pose, PlanningMetrics &metrics)
{
    if (!metrics.success_info.success)
    {
        return; // Nothing more to compute
    }

    // Calculate metrics that are relevant on success
    const auto &traj = robot_traj.joint_trajectory;
    metrics.num_points = traj.points.size();
    const auto &translation_joints = ROBOT_SETUP.body_translation_joints, &rotation_joints = ROBOT_SETUP.body_rotation_joints;
    std::vector<std::string> other_joints;
    for (const auto &name : traj.joint_names)
    {
        if (std::find(translation_joints.begin(), translation_joints.end(), name) == translation_joints.end() &&
            std::find(rotation_joints.begin(), rotation_joints.end(), name) == rotation_joints.end())
            other_joints.push_back(name);
    }
    metrics.joint_length = motion_planning_exp_utils::computeJointTrajectoryLength(traj, other_joints);
    metrics.body_translation = motion_planning_exp_utils::computeJointTrajectoryLength(traj, translation_joints);
    metrics.body_rotation = motion_planning_exp_utils::computeJointTrajectoryLength(traj, rotation_joints);

    robot_trajectory::RobotTrajectory rt(start_state.getRobotModel(), PLANNING_GROUP);
    rt.setRobotTrajectoryMsg(start_state, robot_traj);
    // Measure along the joint-interpolated path, since distances between waypoints alone favor sparse trajectories
    auto cartesian_length = motion_planning_exp_utils::computeCartesianPathLength(
        motion_planning_exp_utils::interpolateTrajectory(rt, PATH_RESOLUTION), EE_LINK);
    metrics.cartesian_length_pos = cartesian_length.position;
    metrics.cartesian_length_or = cartesian_length.orientation;

    // Compute actual pose
    const Eigen::Isometry3d T_w_base = rt.getLastWayPoint().getGlobalLinkTransform(BASE_FRAME);
    const Eigen::Isometry3d T_w_ee = rt.getLastWayPoint().getGlobalLinkTransform(EE_LINK);
    const Eigen::Isometry3d T_base_ee = T_w_base.inverse() * T_w_ee;
    const geometry_msgs::msg::Pose actual = tf2::toMsg(T_base_ee);

    auto final_error = motion_planning_exp_utils::computePoseError(target_pose, actual);
    metrics.final_position_error = final_error.position;
    metrics.final_orientation_error = final_error.orientation;

    return;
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
        if (m.success_info.success || m.success_info.partial_success)
        {
            ++success_count_inc_partial;
            if (m.success_info.success)
            {
                ++success_count;
            }
        }
        else if (m.success_info.validation_failure)
        {
            ++validation_failure_count;
        }
    }

    const double nof_failure = static_cast<double>(total_poses) - static_cast<double>(success_count_inc_partial);
    agg.success_rate = static_cast<double>(success_count) / static_cast<double>(total_poses);
    agg.success_rate_inc_partial = static_cast<double>(success_count_inc_partial) / static_cast<double>(total_poses);
    agg.validation_failure_rate = nof_failure > 0 ? static_cast<double>(validation_failure_count) / nof_failure : 0.0;

    return agg;
}

// Function to compute aggregate central tendencies
AggregateCentralTendencies computeAggregateCentralTendencies(const std::vector<PlanningMetrics> &all_metrics)
{
    AggregateCentralTendencies agg;

    std::vector<size_t> point_counts;
    double total_planning_time = 0.0;
    double total_joint_length = 0.0;
    double total_cartesian_pos = 0.0;
    double total_cartesian_or = 0.0;
    double total_pos_error = 0.0;
    double total_or_error = 0.0;
    int success_count = 0;

    for (const auto &m : all_metrics)
    {
        if (!m.success_info.success)
        {
            continue;
        }
        ++success_count;
        total_planning_time += m.planning_time;
        total_joint_length += m.joint_length;
        total_cartesian_pos += m.cartesian_length_pos;
        total_cartesian_or += m.cartesian_length_or;
        total_pos_error += m.final_position_error;
        total_or_error += m.final_orientation_error;
        point_counts.push_back(m.num_points);
    }

    if (success_count == 0)
    {
        return agg; // Nothing to aggregate
    }

    const double success_count_db = static_cast<double>(success_count);
    agg.avg_planning_time = total_planning_time / success_count_db;
    agg.avg_joint_length = total_joint_length / success_count_db;
    agg.avg_cartesian_length_pos = total_cartesian_pos / success_count_db;
    agg.avg_cartesian_length_or = total_cartesian_or / success_count_db;
    agg.avg_final_position_error = total_pos_error / success_count_db;
    agg.avg_final_orientation_error = total_or_error / success_count_db;

    // Compute median
    std::sort(point_counts.begin(), point_counts.end());
    size_t n = point_counts.size();
    if (n % 2 == 0)
        agg.median_num_points = (point_counts[n / 2 - 1] + point_counts[n / 2]) / 2.0;
    else
        agg.median_num_points = point_counts[n / 2];

    return agg;
}

// Function to write metrics header to CSV
void writeCSVHeader(std::ofstream &csv, const std::vector<std::string> &joint_names,
                    const std::vector<std::string> &planner_names)
{
    csv << "pose_index";
    for (const auto &joint_name : joint_names)
    {
        csv << ",start_" << joint_name;
    }
    csv << ",ik_x,ik_y,ik_z,ik_qx,ik_qy,ik_qz,ik_qw";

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
            << "," << name << "_final_position_error"
            << "," << name << "_final_orientation_error"
            << "," << name << "_failure"
            << "," << name << "_max_joint_step"
            << "," << name << "_valid_without_jump_rule"
            << "," << name << "_raw_point_count"
            << "," << name << "_raw_median_ee_step"
            << "," << name << "_waypoint_check_time"
            << "," << name << "_body_translation"
            << "," << name << "_body_rotation"
            << "," << name << "_elapsed_time";
    }
    csv << ","
        << "common_success"
        << "\n";
}

// Function to write metrics for a single pose to CSV
void writeCSVRow(std::ofstream &csv, size_t pose_idx, const moveit::core::RobotState &start_state,
                 const std::vector<std::string> &joint_names, const geometry_msgs::msg::Pose &pose,
                 const std::vector<PlanningMetrics> &metrics_list, bool common_success)
{
    csv << pose_idx;
    for (const auto &joint_name : joint_names)
    {
        csv << "," << start_state.getVariablePosition(joint_name);
    }
    csv << "," << pose.position.x << "," << pose.position.y << "," << pose.position.z << ","
        << pose.orientation.x << "," << pose.orientation.y << "," << pose.orientation.z << "," << pose.orientation.w;

    for (const auto &m : metrics_list)
    {
        csv << "," << (m.success_info.success ? 1 : 0) << "," << (m.success_info.partial_success ? 1 : 0) << ","
            << (m.success_info.validation_failure ? 1 : 0) << "," << m.planning_time << "," << m.num_points << ","
            << m.joint_length << "," << m.cartesian_length_pos << "," << m.cartesian_length_or << ","
            << m.final_position_error << "," << m.final_orientation_error << "," << m.failure << "," << m.max_joint_step
            << "," << m.valid_without_jump_rule << "," << m.raw_num_points << "," << m.median_ee_step << ","
            << m.waypoint_check_time << "," << m.body_translation << "," << m.body_rotation << "," << m.elapsed_time;
    }
    csv << "," << (common_success ? 1 : 0) << "\n";
}

// Function to write aggregate metrics to CSV
void writeCSVAggregates(std::ofstream &csv, size_t nof_joints, const std::vector<AggregateMetrics> &agg_list)
{
    csv << "AGGREGATES,,,,,,," << std::string(nof_joints, ',');

    for (size_t i = 0; i < agg_list.size(); ++i)
    {
        const auto &agg = agg_list[i];
        csv << "," << agg.rates.success_rate << "," << agg.rates.success_rate_inc_partial << ","
            << agg.rates.validation_failure_rate << "," << agg.central_tendencies.avg_planning_time << ","
            << agg.central_tendencies.median_num_points << "," << agg.central_tendencies.avg_joint_length << ","
            << agg.central_tendencies.avg_cartesian_length_pos << "," << agg.central_tendencies.avg_cartesian_length_or
            << "," << agg.central_tendencies.avg_final_position_error << ","
            << agg.central_tendencies.avg_final_orientation_error << ",,,,,,,,,"; // No aggregates of the last columns
    }
    csv << ","
        << "\n"; // <- comma placeholder for unused common success column
}

// Function to write aggregate summary to CSV
void writeAggregateSummary(std::ofstream &csv, const std::vector<AggregateMetrics> &agg_list,
                           const std::vector<std::string> &planner_names, size_t common_success_pose_count,
                           size_t total_poses)
{
    csv << "Common-success pose count: " << common_success_pose_count << "/" << total_poses << "\n";
    csv << "planner,success_rate,success_rate_inc_partial,validation_failure_rate,avg_planning_time,median_num_points,"
           "avg_joint_length,avg_cartesian_length_pos,"
           "avg_cartesian_length_or,avg_final_position_error,avg_final_orientation_error\n";
    for (size_t i = 0; i < agg_list.size(); ++i)
    {
        const auto &agg = agg_list[i];
        csv << planner_names[i] << "," << agg.rates.success_rate << "," << agg.rates.success_rate_inc_partial << ","
            << agg.rates.validation_failure_rate << "," << agg.central_tendencies.avg_planning_time << ","
            << agg.central_tendencies.median_num_points << "," << agg.central_tendencies.avg_joint_length << ","
            << agg.central_tendencies.avg_cartesian_length_pos << "," << agg.central_tendencies.avg_cartesian_length_or
            << "," << agg.central_tendencies.avg_final_position_error << ","
            << agg.central_tendencies.avg_final_orientation_error << "\n";
    }
}

// Function to write aggregate summary to CSV considering planners that meet a minimum success-rate threshold
void writeThresholdAggregateSummary(std::ofstream &csv, const std::vector<AggregateMetrics> &agg_list,
                                    const std::vector<std::string> &planner_names, size_t common_success_pose_count,
                                    size_t total_poses, double threshold)
{
    csv << "Summary considers planners with success rate >= " << threshold << "\n";
    writeAggregateSummary(csv, agg_list, planner_names, common_success_pose_count,
                          total_poses); // Reuse existing writer
}
// Function to parse the CCA planner ID (e.g. CCA_ROT_g0.001000) and extract the base ID and approach gamma.
// IDs without a gamma suffix (e.g. CCA_ROT) use DEFAULT_APPROACH_GAMMA.
std::pair<std::string, double> parseCcaPlannerId(const std::string &planner_id)
{
    const std::string marker = "_g";
    auto pos = planner_id.rfind(marker);
    if (pos == std::string::npos)
        return {planner_id, DEFAULT_APPROACH_GAMMA};
    std::string base = planner_id.substr(0, pos);
    double gamma = std::stod(planner_id.substr(pos + marker.size()));
    return {base, gamma};
}

// Function to get a CCA planning request with common parameters set, and variant-specific parameters set based on the
// planner ID
cca_ros::PlanningRequest getCcaPlanningRequestBase(const std::string &planner_id)
{
    cca_ros::PlanningRequest cca_req; // Function output
    cca_req.planning_group = ROBOT_SETUP.cca_planning_group;

    // Parse the planner ID to determine the CCA variant and approach gamma
    auto [base_id, approach_gamma] = parseCcaPlannerId(planner_id);

    // Select the IK solver
    if (base_id.ends_with(CCA_PROJECTION_SUFFIX))
    {
        base_id.erase(base_id.size() - CCA_PROJECTION_SUFFIX.size());
        cca_req.planner_config.ik_formulation = cc_affordance_planner::IkFormulation::PROJECTION;
        cca_req.planner_config.update_method = cc_affordance_planner::UpdateMethod::BEST;
        cca_req.planner_config.ik_max_itr = CCA_PROJECTION_IK_MAX_ITR;
    }
    else
    {
        cca_req.planner_config.ik_formulation = cc_affordance_planner::IkFormulation::LOOP_CLOSURE;
        cca_req.planner_config.update_method = cc_affordance_planner::UpdateMethod::INVERSE;
        cca_req.planner_config.ik_max_itr = CCA_LOOP_CLOSURE_IK_MAX_ITR;
    }

    if (base_id == "CCA_DEFAULT")
    {
        cca_req.task_description =
            cc_affordance_planner::TaskDescription(cc_affordance_planner::PlanningType::CARTESIAN_GOAL);
    }
    else
    {
        const double epsilon = 1e-5;
        const Eigen::Vector3d rand_axis = Eigen::Vector3d(1.0, 1.0, 1.0).normalized(); // Arbitrary axis
        const Eigen::Vector3d rand_location = Eigen::Vector3d(1.0, 1.0, 1.0);          // Arbitrary location
        cca_req.task_description.motion_type =
            cc_affordance_planner::MotionType::APPROACH; // Cartesian planning is a special case of approach
        cca_req.task_description.vir_screw_order =
            affordance_util::VirtualScrewOrder::NONE; // No extra EE orientation freedom
        cca_req.task_description.affordance_info.axis = rand_axis;
        cca_req.task_description.affordance_info.location = rand_location;
        cca_req.task_description.goal.affordance = epsilon;

        if (base_id == "CCA_ROT")
        {
            cca_req.task_description.affordance_info.type = affordance_util::ScrewType::ROTATION;
        }
        else if (base_id == "CCA_TRANS")
        {
            cca_req.task_description.affordance_info.type = affordance_util::ScrewType::TRANSLATION;
            cca_req.task_description.affordance_info.location =
                Eigen::Vector3d::Zero(); // Doesn't matter for pure translation
        }
        else if (base_id == "CCA_SCREW")
        {
            cca_req.task_description.affordance_info.type = affordance_util::ScrewType::SCREW;
            cca_req.task_description.affordance_info.pitch = epsilon;
        }
        else
        {
            throw std::runtime_error("Unknown CCA planner ID: " + base_id);
        }
    }

    // Set parameters common to all CCA variants
    cca_req.task_description.trajectory_density = CCA_TRAJECTORY_DENSITY;
    cca_req.task_description.approach_gamma = approach_gamma;

    return cca_req;
}

// Main
// Function to get the CCA description of an affordance
affordance_util::ScrewInfo getScrewInfo(const motion_planning_exp_utils::Affordance &affordance)
{
    affordance_util::ScrewInfo screw_info;
    screw_info.axis = affordance.axis;
    screw_info.location = affordance.location;
    if (affordance.type == "rotation")
    {
        screw_info.type = affordance_util::ScrewType::ROTATION;
    }
    else if (affordance.type == "translation")
    {
        screw_info.type = affordance_util::ScrewType::TRANSLATION;
    }
    else if (affordance.type == "screw")
    {
        screw_info.type = affordance_util::ScrewType::SCREW;
        screw_info.pitch = affordance.pitch;
    }
    else
    {
        throw std::runtime_error("Unknown affordance type: " + affordance.type);
    }
    return screw_info;
}

// Function to turn a CCA request into the post-grasp motion of an affordance, starting at the grasp. The grasp is rigid, i.e.
// the end effector moves with the object.
void setPostGraspTask(const motion_planning_exp_utils::Affordance &affordance, cca_ros::PlanningRequest &cca_req)
{
    cc_affordance_planner::TaskDescription task(cc_affordance_planner::PlanningType::AFFORDANCE);
    task.vir_screw_order = affordance_util::VirtualScrewOrder::NONE;
    task.trajectory_density = CCA_POST_GRASP_TRAJECTORY_DENSITY;
    task.affordance_info = getScrewInfo(affordance);
    task.goal.affordance = affordance.displacement;
    cca_req.task_description = task;
}

// Function to plan and validate the post-grasp motion for the affordance filter, with LC-IK and with projection
std::vector<motion_planning_exp_utils::PostGraspResult> checkPostGrasp(
    const affordance_util::RobotConfig &robot_config, const planning_scene::PlanningSceneConstPtr &planning_scene,
    const moveit::core::RobotState &grasp_state, const motion_planning_exp_utils::Affordance &affordance)
{
    using motion_planning_exp_utils::PostGraspResult;
    const auto check = [&](const std::string &planner_id, cc_affordance_planner::UpdateMethod update_method) {
        cca_ros::PlanningRequest cca_req = getCcaPlanningRequestBase(planner_id);
        setPostGraspTask(affordance, cca_req);
        cca_req.planner_config.update_method = update_method;
        PlanningMetrics metrics;
        moveit_msgs::msg::RobotTrajectory trajectory;
        planWithCca(planning_scene, robot_config, grasp_state, cca_req, metrics, trajectory);
        if (!metrics.complete)
            return PostGraspResult::INCOMPLETE;

        validateTrajectory(planning_scene, grasp_state, trajectory, metrics);
        if (metrics.success_info.success)
            return PostGraspResult::SUCCESS;
        if (metrics.max_joint_step > MAX_JOINT_STEP)
            return PostGraspResult::JOINT_JUMP;
        robot_trajectory::RobotTrajectory rt(planning_scene->getRobotModel(), PLANNING_GROUP);
        rt.setRobotTrajectoryMsg(grasp_state, trajectory);
        for (size_t i = 0; i < rt.getWayPointCount(); ++i)
        {
            if (!rt.getWayPoint(i).satisfiesBounds(rt.getGroup()))
                return PostGraspResult::JOINT_LIMITS;
        }
        return PostGraspResult::COLLISION;
    };

    // UpdateMethod::BEST returns whichever of inverse and transpose completes a path first, which can differ between runs.
    // Checking the paths of both gives a repeatable result.
    using cc_affordance_planner::UpdateMethod;
    const std::string projection_id = "CCA_ROT" + CCA_PROJECTION_SUFFIX;
    auto transpose = std::async(std::launch::async, check, projection_id, UpdateMethod::TRANSPOSE);
    const PostGraspResult inverse = check(projection_id, UpdateMethod::INVERSE);
    return {check("CCA_ROT", UpdateMethod::INVERSE), std::max(inverse, transpose.get())};
}

// Struct to hold the result of one phase of a full sequence
struct PhaseResult
{
    PlanningMetrics metrics;
    std::string failure = "not_attempted"; // Or the one in the metrics
    moveit_msgs::msg::RobotTrajectory trajectory;
};

// Function to validate a planned phase, the same way as in the other experiments, and to compute its metrics
void finishPhase(const planning_scene::PlanningSceneConstPtr &planning_scene,
                 const moveit::core::RobotState &start_state, const Eigen::Isometry3d &target, PhaseResult &result)
{
    if (result.metrics.complete)
    {
        validateTrajectory(planning_scene, start_state, result.trajectory, result.metrics);
    }
    result.failure = result.metrics.failure;
    computeMetricsFromTrajectory(result.trajectory, start_state, tf2::toMsg(target), result.metrics);
}

// Function to get the end-effector pose after moving along an affordance with a rigid grasp
Eigen::Isometry3d moveAlongAffordance(const motion_planning_exp_utils::Affordance &affordance,
                                      const Eigen::Isometry3d &pose)
{
    Eigen::Isometry3d motion = Eigen::Isometry3d::Identity();
    if (affordance.type == "translation")
    {
        motion.translation() = affordance.displacement * affordance.axis;
    }
    else
    {
        motion.linear() = Eigen::AngleAxisd(affordance.displacement, affordance.axis).toRotationMatrix();
        motion.translation() = affordance.location - motion.linear() * affordance.location +
                               affordance.pitch * affordance.displacement * affordance.axis;
    }
    return motion * pose;
}

// Function to get the motion from the original grasp to the candidate grasp at theta_grasp: a pure rotation about the affordance
// axis. Without the pitch of a screw, since rotating the grasp does not move the object along the axis. So theta_grasp and
// theta_grasp - 360 deg are the same grasp.
motion_planning_exp_utils::Affordance getGraspRotation(const motion_planning_exp_utils::Affordance &affordance,
                                                       double theta_grasp)
{
    motion_planning_exp_utils::Affordance rotation = affordance;
    rotation.type = "rotation";
    rotation.pitch = 0.0;
    rotation.displacement = theta_grasp;
    return rotation;
}

// Function to get the robot state at the end of an approach
moveit::core::RobotState getGraspState(const planning_scene::PlanningSceneConstPtr &planning_scene,
                                       const PhaseResult &approach)
{
    const auto &trajectory = approach.trajectory.joint_trajectory;
    moveit::core::RobotState grasp_state = planning_scene->getCurrentState();
    grasp_state.setVariablePositions(trajectory.joint_names, trajectory.points.back().positions);
    grasp_state.update();
    return grasp_state;
}

// Function to plan the approach to a grasp at theta_grasp, without the validation
void planCcaApproach(const affordance_util::RobotConfig &robot_config,
                     const planning_scene::PlanningSceneConstPtr &planning_scene, const std::string &planner_id,
                     const motion_planning_exp_utils::Affordance &affordance, const Eigen::Isometry3d &T_base_grasp,
                     double theta_grasp, PhaseResult &result)
{
    cca_ros::PlanningRequest cca_req = getCcaPlanningRequestBase(planner_id);
    cca_req.task_description.affordance_info = getScrewInfo(affordance);
    cca_req.task_description.goal.affordance = theta_grasp;
    cca_req.task_description.goal.canonical_pose = T_base_grasp.matrix(); // Grasp at theta_grasp = 0
    planWithCca(planning_scene, robot_config, planning_scene->getCurrentState(), cca_req, result.metrics,
                result.trajectory);
}

// Function to plan the post-grasp motion from a grasp, without the validation
void planCcaPostGrasp(const affordance_util::RobotConfig &robot_config,
                      const planning_scene::PlanningSceneConstPtr &planning_scene, const std::string &planner_id,
                      const motion_planning_exp_utils::Affordance &affordance,
                      const moveit::core::RobotState &grasp_state, PhaseResult &result)
{
    cca_ros::PlanningRequest cca_req = getCcaPlanningRequestBase(planner_id);
    setPostGraspTask(affordance, cca_req);
    planWithCca(planning_scene, robot_config, grasp_state, cca_req, result.metrics, result.trajectory);
}

// Function to validate the post-grasp motion after an approach. Does not count if the approach failed.
void finishPostGrasp(const planning_scene::PlanningSceneConstPtr &planning_scene,
                     const motion_planning_exp_utils::Affordance &affordance,
                     const moveit::core::RobotState &grasp_state, const PhaseResult &approach, PhaseResult &result)
{
    // Measure the error against the affordance from where the approach actually ended
    const Eigen::Isometry3d T_base_ee = grasp_state.getGlobalLinkTransform(BASE_FRAME).inverse() *
                                        grasp_state.getGlobalLinkTransform(EE_LINK);
    finishPhase(planning_scene, grasp_state, moveAlongAffordance(affordance, T_base_ee), result);
    if (!approach.metrics.success_info.success)
    {
        result.failure = "not_attempted";
        result.metrics.success_info.success = false;
    }
}

// Function to plan the post-grasp motion from the end of an approach. Not attempted if the approach failed. If the approach
// only failed the joint jump rule, it is still planned to record its steps, but does not count, so that the results can be
// evaluated for other thresholds.
PhaseResult planPostGrasp(const affordance_util::RobotConfig &robot_config,
                          const planning_scene::PlanningSceneConstPtr &planning_scene, const std::string &planner_id,
                          const motion_planning_exp_utils::Affordance &affordance, const PhaseResult &approach)
{
    PhaseResult result;
    if (!approach.metrics.valid_without_jump_rule)
    {
        return result;
    }
    const moveit::core::RobotState grasp_state = getGraspState(planning_scene, approach);
    planCcaPostGrasp(robot_config, planning_scene, planner_id, affordance, grasp_state, result);
    finishPostGrasp(planning_scene, affordance, grasp_state, approach, result);
    return result;
}

// Function to apply the joint jump rule to the raw waypoints of a CCA path that passed the waypoint check. CCA's trajectory
// has its raw waypoints, so this is the same as the rule in the validation.
void applyJointJumpRule(PhaseResult &result)
{
    const auto &points = result.trajectory.joint_trajectory.points;
    for (size_t i = 1; result.metrics.success_info.success && i < points.size(); ++i)
    {
        for (size_t j = 0; j < points[i].positions.size(); ++j)
        {
            if (std::abs(points[i].positions[j] - points[i - 1].positions[j]) > MAX_JOINT_STEP)
            {
                result.metrics.success_info.success = false;
                result.metrics.failure = "joint_jump";
                break;
            }
        }
    }
}

// Struct to hold the result of planning with several candidate grasps
struct FreeGraspResult
{
    PhaseResult approach, post_grasp; // Of the chosen candidate
    std::optional<size_t> chosen;     // Index in FREE_GRASPS. None if no candidate passed.
    double planning_time = 0.0;       // Until the first candidate passed, or until all failed
    std::vector<std::pair<PhaseResult, PhaseResult>> candidates; // Approach and post-grasp of each, without the validation

    // theta_grasp of the chosen candidate, radians. 0 if there is none.
    double getThetaGrasp() const
    {
        return chosen ? FREE_GRASPS[*chosen] * M_PI / 180.0 : 0.0;
    }
};

// Function to plan approach and post-grasp for the candidate grasps FREE_GRASPS in parallel, one thread each. Takes the first
// candidate that has a complete path for both phases that passes CCA's waypoint check and the joint jump rule. Only that one
// gets the shared validation, outside of the planning time. The library cannot cancel a plan through the interface used here, so the other threads finish, also
// outside of the planning time, but before this function returns.
FreeGraspResult planWithFreeGrasp(const affordance_util::RobotConfig &robot_config,
                                  const planning_scene::PlanningSceneConstPtr &planning_scene,
                                  const std::string &planner_id,
                                  const motion_planning_exp_utils::Affordance &affordance,
                                  const Eigen::Isometry3d &T_base_grasp)
{
    std::mutex mutex;
    std::condition_variable candidate_returned;
    size_t nof_returned = 0;
    FreeGraspResult result;
    std::optional<size_t> &chosen = result.chosen;
    auto &candidates = result.candidates;
    candidates.resize(FREE_GRASPS.size());

    const auto start_time = std::chrono::steady_clock::now();
    {
        std::vector<std::jthread> threads; // Joined at the end of the scope
        threads.reserve(candidates.size());
        for (size_t i = 0; i < candidates.size(); ++i)
        {
            threads.emplace_back([&, i]() {
                auto &[approach, post_grasp] = candidates[i];
                const double theta_grasp = FREE_GRASPS[i] * M_PI / 180.0;
                planCcaApproach(robot_config, planning_scene, planner_id, getGraspRotation(affordance, theta_grasp),
                                T_base_grasp, theta_grasp, approach);
                applyJointJumpRule(approach);
                if (approach.metrics.success_info.success)
                {
                    planCcaPostGrasp(robot_config, planning_scene, planner_id, affordance,
                                     getGraspState(planning_scene, approach), post_grasp);
                    applyJointJumpRule(post_grasp);
                }
                const std::lock_guard<std::mutex> lock(mutex);
                ++nof_returned;
                if (!chosen && post_grasp.metrics.success_info.success)
                {
                    chosen = i;
                }
                candidate_returned.notify_one();
            });
        }
        std::unique_lock<std::mutex> lock(mutex);
        candidate_returned.wait(lock, [&]() { return chosen || nof_returned == candidates.size(); });
        result.planning_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
        lock.unlock();
    }

    if (!chosen)
    {
        result.approach.failure = "no_candidate";
        return result;
    }
    std::tie(result.approach, result.post_grasp) = candidates[*chosen];
    const moveit::core::RobotState grasp_state = getGraspState(planning_scene, result.approach);
    finishPhase(planning_scene, planning_scene->getCurrentState(),
                moveAlongAffordance(getGraspRotation(affordance, result.getThetaGrasp()), T_base_grasp), result.approach);
    finishPostGrasp(planning_scene, affordance, grasp_state, result.approach, result.post_grasp);
    return result;
}

// Function to join the approach and the post-grasp motion. Succeeds if both do, and takes the time of both.
PhaseResult joinPhases(const moveit::core::RobotState &start_state, const Eigen::Isometry3d &target,
                       const PhaseResult &approach, const PhaseResult &post_grasp)
{
    PhaseResult full;
    full.failure = approach.failure != "none" ? approach.failure : post_grasp.failure;
    full.metrics.success_info.success = full.failure == "none";
    full.metrics.valid_without_jump_rule =
        approach.metrics.valid_without_jump_rule && post_grasp.metrics.valid_without_jump_rule;
    full.metrics.complete = approach.metrics.complete && post_grasp.metrics.complete;
    full.metrics.elapsed_time = approach.metrics.elapsed_time;
    if (approach.metrics.success_info.success)
    {
        full.metrics.elapsed_time += post_grasp.metrics.elapsed_time;
    }
    full.metrics.waypoint_check_time = approach.metrics.waypoint_check_time + post_grasp.metrics.waypoint_check_time;
    full.metrics.raw_num_points = approach.metrics.raw_num_points + post_grasp.metrics.raw_num_points;
    for (const auto *phase : {&approach, &post_grasp}) // Largest step that the joint jump rule applies to
    {
        if (phase->metrics.jump_rule_applies)
            full.metrics.max_joint_step = std::max(full.metrics.max_joint_step, phase->metrics.max_joint_step);
    }
    if (full.metrics.success_info.success)
    {
        full.metrics.planning_time = approach.metrics.planning_time + post_grasp.metrics.planning_time;
        robot_trajectory::RobotTrajectory rt(start_state.getRobotModel(), PLANNING_GROUP);
        robot_trajectory::RobotTrajectory rt_post_grasp(start_state.getRobotModel(), PLANNING_GROUP);
        rt.setRobotTrajectoryMsg(start_state, approach.trajectory);
        rt_post_grasp.setRobotTrajectoryMsg(start_state, post_grasp.trajectory);
        rt.append(rt_post_grasp, 0.0, 1); // Without its first waypoint, which is the last one of the approach
        rt.getRobotTrajectoryMsg(full.trajectory);
        computeMetricsFromTrajectory(full.trajectory, start_state, tf2::toMsg(target), full.metrics);
    }
    return full;
}

// Function to write one phase of a full sequence as a CSV row. Metrics are empty if the phase failed.
void writeFullSequenceRow(std::ofstream &csv, size_t task_idx, const std::string &affordance_type,
                          const std::string &method, const std::string &approach_planner, const std::string &phase,
                          const PhaseResult &result, const FreeGraspResult *free_grasp = nullptr)
{
    const PlanningMetrics &m = result.metrics;
    csv << task_idx << "," << affordance_type << "," << method << "," << approach_planner << "," << phase << ","
        << m.success_info.success << "," << result.failure;
    if (m.success_info.success)
    {
        csv << "," << m.planning_time << "," << m.num_points << "," << m.joint_length << "," << m.cartesian_length_pos
            << "," << m.cartesian_length_or << "," << m.final_position_error << ","
            << m.final_orientation_error;
    }
    else
    {
        csv << ",,,,,,,";
    }
    csv << "," << m.valid_without_jump_rule;
    if (m.complete)
    {
        csv << "," << m.max_joint_step << "," << m.raw_num_points << "," << m.waypoint_check_time;
    }
    else
    {
        csv << ",,,";
    }
    csv << "," << m.elapsed_time << ",";
    if (free_grasp)
    {
        if (free_grasp->chosen)
        {
            csv << FREE_GRASPS[*free_grasp->chosen];
        }
        csv << "," << FREE_GRASPS.size() << "," << std::thread::hardware_concurrency();
    }
    else
    {
        csv << ",,";
    }
    if (m.success_info.success)
        csv << "," << m.body_translation << "," << m.body_rotation;
    else
        csv << ",,";
    csv << "\n";
}

// Function to write why one candidate of a failed Unified task failed, as a CSV row. For the waypoint check, looks up the
// waypoint at which the check stopped, the joints beyond their limits there, by how much, and the colliding link pairs. Not
// timed. The phases must not have been attempted after one that failed.
void writeFailureCauseRow(std::ofstream &csv, const planning_scene::PlanningSceneConstPtr &planning_scene,
                          size_t task_idx, const std::string &affordance_type, const std::string &method,
                          double theta_grasp_deg, bool chosen, const PhaseResult &approach,
                          const PhaseResult &post_grasp)
{
    const bool approach_failed = approach.failure != "none";
    const PhaseResult &failed = approach_failed ? approach : post_grasp;
    csv << task_idx << "," << affordance_type << "," << method << "," << theta_grasp_deg << "," << chosen << ","
        << (failed.failure == "none" ? "" : approach_failed ? "approach" : "post_grasp") << "," << failed.failure << ",";

    std::string waypoint, joints, excess, link_pairs;
    if (failed.failure == "waypoint_check")
    {
        const auto add = [](std::string &list, const std::string &item) { list += (list.empty() ? "" : ";") + item; };
        const auto &trajectory = failed.trajectory.joint_trajectory;
        moveit::core::RobotState state = planning_scene->getCurrentState();
        for (size_t i = 0; i < trajectory.points.size(); ++i)
        {
            state.setVariablePositions(trajectory.joint_names, trajectory.points[i].positions);
            if (isWaypointValid(planning_scene, state))
            {
                continue;
            }
            waypoint = std::to_string(i);
            for (const auto *joint : state.getJointModelGroup(PLANNING_GROUP)->getActiveJointModels())
            {
                if (!state.satisfiesBounds(joint))
                {
                    const auto &bounds = joint->getVariableBounds()[0];
                    const double position = state.getVariablePosition(joint->getName());
                    add(joints, joint->getName());
                    add(excess, std::to_string(position > bounds.max_position_ ? position - bounds.max_position_
                                                                               : position - bounds.min_position_));
                }
            }
            collision_detection::CollisionResult::ContactMap contacts;
            planning_scene->getCollidingPairs(contacts, std::as_const(state), PLANNING_GROUP);
            for (const auto &contact : contacts)
            {
                add(link_pairs, contact.first.first + "/" + contact.first.second);
            }
            break;
        }
    }
    csv << waypoint << "," << joints << "," << excess << "," << link_pairs << "\n";
}

// Function to write the failure causes of a task that Unified_free did not solve, one row per candidate
void writeFreeGraspFailureCauses(std::ofstream &csv, const planning_scene::PlanningSceneConstPtr &planning_scene,
                                 size_t task_idx, const motion_planning_exp_utils::Affordance &affordance,
                                 const std::string &method, const Eigen::Isometry3d &T_base_grasp,
                                 const FreeGraspResult &result)
{
    for (size_t i = 0; i < result.candidates.size(); ++i)
    {
        auto [approach, post_grasp] = result.candidates[i];
        if (!approach.metrics.success_info.success)
        {
            approach.failure = approach.metrics.failure;
        }
        else
        {
            // Apply the validation as for a chosen one
            const moveit::core::RobotState grasp_state = getGraspState(planning_scene, approach);
            const auto to_grasp = getGraspRotation(affordance, FREE_GRASPS[i] * M_PI / 180.0);
            const bool post_grasp_planned = post_grasp.metrics.success_info.success;
            finishPhase(planning_scene, planning_scene->getCurrentState(), moveAlongAffordance(to_grasp, T_base_grasp),
                        approach);
            if (post_grasp_planned)
            {
                finishPostGrasp(planning_scene, affordance, grasp_state, approach, post_grasp);
            }
            else
            {
                post_grasp.failure = post_grasp.metrics.failure;
            }
        }
        writeFailureCauseRow(csv, planning_scene, task_idx, affordance.type, method, FREE_GRASPS[i], result.chosen == i,
                             approach, post_grasp);
    }
}

// Function to run the full-sequence experiment: approach, grasp (theta_grasp = 0) and post-grasp motion of every task, each
// from its own start. Compares
//   Unified         approach and post-grasp with CCA and LC-IK
//   Unified_free    the same with the first of several grasps about the affordance axis that works, for rotations and screws
//   MoveIt+CCA_PROJ approach with each OMPL planner, computeCartesianPath and Pilz LIN, post-grasp with CCA and projection
//   MoveIt+CCA_LC   the same MoveIt approach paths, post-grasp with CCA and LC-IK
void runFullSequence(const affordance_util::RobotConfig &robot_config,
                     const planning_pipeline::PlanningPipelinePtr &pipeline,
                     const planning_pipeline::PlanningPipelinePtr &pilz_pipeline,
                     const planning_scene::PlanningScenePtr &planning_scene,
                     const std::vector<moveit::core::RobotStatePtr> &start_states,
                     const std::vector<motion_planning_exp_utils::TaskQuery> &tasks,
                     const std::vector<std::string> &approach_planner_ids, const std::string &csv_path,
                     const std::string &failure_causes_csv_path,
                     const rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr &display_publisher,
                     const rclcpp::Logger &logger)
{
    const std::string lc_id = "CCA_ROT", projection_id = "CCA_ROT" + CCA_PROJECTION_SUFFIX;
    std::map<std::string, int> nof_successful; // Full sequences, by method and approach planner

    std::ofstream csv(csv_path);
    csv << std::fixed << std::setprecision(10);
    csv << "task,affordance,method,approach_planner,phase,success,failure,planning_time,trajectory_point_count,"
           "joint_length,cartesian_length_pos,cartesian_length_or,final_position_error,"
           "final_orientation_error,valid_without_jump_rule,max_joint_step,raw_point_count,"
           "waypoint_check_time,elapsed_time,theta_grasp_deg,num_threads,num_cores,body_translation,body_rotation\n";
    std::ofstream causes_csv(failure_causes_csv_path);
    causes_csv << "task,affordance,method,theta_grasp_deg,chosen,phase,failure,first_invalid_waypoint,joints_beyond_limits,"
                  "limit_excess,colliding_links\n";

    for (size_t task_idx = 0; task_idx < tasks.size(); ++task_idx)
    {
        planning_scene->setCurrentState(*start_states[task_idx]);
        const moveit::core::RobotState &start_state = planning_scene->getCurrentState();
        const auto &affordance = tasks[task_idx].affordance;
        Eigen::Isometry3d T_base_grasp;
        tf2::fromMsg(tasks[task_idx].grasp.pose, T_base_grasp);
        const Eigen::Isometry3d T_base_goal = moveAlongAffordance(affordance, T_base_grasp);

        const auto finish_method = [&](const std::string &method, const std::string &approach_planner,
                                       const PhaseResult &approach, const PhaseResult &post_grasp,
                                       const Eigen::Isometry3d &T_goal, const FreeGraspResult *free_grasp = nullptr) {
            PhaseResult full = joinPhases(start_state, T_goal, approach, post_grasp);
            if (free_grasp) // The candidates run in parallel
            {
                full.metrics.planning_time = free_grasp->planning_time;
                full.metrics.elapsed_time = free_grasp->planning_time;
            }
            writeFullSequenceRow(csv, task_idx, affordance.type, method, approach_planner, "approach", approach, free_grasp);
            writeFullSequenceRow(csv, task_idx, affordance.type, method, approach_planner, "post_grasp", post_grasp,
                                 free_grasp);
            writeFullSequenceRow(csv, task_idx, affordance.type, method, approach_planner, "full", full, free_grasp);
            nof_successful[method + " " + approach_planner] += full.metrics.success_info.success;
            if (VISUALIZE && full.metrics.success_info.success)
            {
                moveit_msgs::msg::DisplayTrajectory display;
                moveit::core::robotStateToRobotStateMsg(start_state, display.trajectory_start);
                display.trajectory.push_back(full.trajectory);
                display_publisher->publish(display);
                rclcpp::sleep_for(std::chrono::seconds(static_cast<int>(MOVEIT_VISUALIZATION_TIME_SECS)));
            }
        };

        // Unified
        const auto plan_unified = [&]() {
            PhaseResult approach;
            planCcaApproach(robot_config, planning_scene, lc_id, affordance, T_base_grasp, 0.0, approach);
            finishPhase(planning_scene, start_state, T_base_grasp, approach);
            const PhaseResult post_grasp = planPostGrasp(robot_config, planning_scene, lc_id, affordance, approach);
            return std::make_pair(approach, post_grasp);
        };
        plan_unified(); // Warm-up, not recorded. The first method would otherwise start with cold caches.
        const auto [unified_approach, unified_post_grasp] = plan_unified();
        finish_method("Unified", "CCA", unified_approach, unified_post_grasp, T_base_goal);
        if (!unified_post_grasp.metrics.success_info.success)
        {
            writeFailureCauseRow(causes_csv, planning_scene, task_idx, affordance.type, "Unified", 0.0, true,
                                 unified_approach, unified_post_grasp);
        }

        // Unified with a free grasp. Translations have no grasps to choose from.
        if (affordance.type != "translation")
        {
            const FreeGraspResult free_grasp =
                planWithFreeGrasp(robot_config, planning_scene, lc_id, affordance, T_base_grasp);
            const Eigen::Isometry3d T_base_chosen =
                moveAlongAffordance(getGraspRotation(affordance, free_grasp.getThetaGrasp()), T_base_grasp);
            finish_method("Unified_free", "CCA", free_grasp.approach, free_grasp.post_grasp,
                          moveAlongAffordance(affordance, T_base_chosen), &free_grasp);
            if (!free_grasp.post_grasp.metrics.success_info.success)
            {
                writeFreeGraspFailureCauses(causes_csv, planning_scene, task_idx, affordance, "Unified_free", T_base_grasp,
                                            free_grasp);
            }
        }

        // MoveIt approach, then both post-grasp solvers from the same approach path
        for (const auto &planner_id : approach_planner_ids)
        {
            PhaseResult approach;
            if (planner_id == CARTESIAN_PATH_PLANNER_ID)
            {
                planWithCartesianPath(planning_scene, tasks[task_idx].grasp.pose, approach.metrics,
                                      approach.trajectory);
            }
            else
            {
                planWithMoveIt(planner_id == PILZ_LIN_PLANNER_ID ? pilz_pipeline : pipeline, planning_scene, planner_id,
                               tasks[task_idx].grasp.pose, approach.metrics, approach.trajectory);
            }
            finishPhase(planning_scene, start_state, T_base_grasp, approach);
            finish_method("MoveIt+CCA_PROJ", planner_id, approach,
                          planPostGrasp(robot_config, planning_scene, projection_id, affordance, approach),
                          T_base_goal);
            finish_method("MoveIt+CCA_LC", planner_id, approach,
                          planPostGrasp(robot_config, planning_scene, lc_id, affordance, approach),
                          T_base_goal);
        }
        csv.flush(); // Keep the finished rows if the run is interrupted
        causes_csv.flush();
        RCLCPP_INFO(logger, "Completed task %zu/%zu", task_idx + 1, tasks.size());
    }
    for (const auto &[method, count] : nof_successful)
        RCLCPP_INFO(logger, "%s - Full sequences: %d/%zu", method.c_str(), count, tasks.size());
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto cca = std::make_shared<CcaSpot>("cca_approach_exp", rclcpp::NodeOptions());
    auto node = cca->get_node(); // CcaRos holds the ROS node
    RCLCPP_INFO(node->get_logger(), "cca_approach_exp node is active");

    // Declare MoveIt parameters
    if (!node->has_parameter("robot_description"))
    {
        node->declare_parameter<std::string>("robot_description", "");
    }
    node->declare_parameter<std::string>("robot_description_semantic", "");
    node->declare_parameter<std::string>("robot_description_kinematics", "");

    setRobot(node->declare_parameter<std::string>("robot"));

    // Experiment to run, see getPlannerIds
    const std::string experiment = node->declare_parameter<std::string>("experiment", "pose_goal");
    const bool skip_star_planners = node->declare_parameter<bool>("skip_star_planners", false);
    const std::vector<std::string> planner_ids = getPlannerIds(experiment, skip_star_planners);

    // Query file to run. If sample_to is set, sample a new query file to that path instead and exit. With
    // sample_unrestricted, without the start and goal criteria and without tasks.
    const std::string query_file = node->declare_parameter<std::string>("query_file", "");
    const std::string sample_to = node->declare_parameter<std::string>("sample_to", "");
    const bool sample_unrestricted = node->declare_parameter<bool>("sample_unrestricted", false);

    // Spin the node
    std::jthread spinner_thread([node]() { rclcpp::spin(node); });

    // Initialize MoveGroup config
    motion_planning_exp_utils::MoveGroupConfig move_group_config;
    move_group_config.planning_group = PLANNING_GROUP;
    move_group_config.ee_link = EE_LINK;
    move_group_config.base_frame = BASE_FRAME;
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
    if (VISUALIZE)
    {
        rviz_visual_tools_.reset(new rviz_visual_tools::RvizVisualTools(BASE_FRAME, CCA_VIZ_MARKER_ARRAY_TOPIC, node));
        rviz_visual_tools_->loadMarkerPub();
    }

    // Initialize MoveGroup
    moveit::planning_interface::MoveGroupInterface::Options move_group_options(PLANNING_GROUP, ROBOT_DESCRIPTION_TOPIC,
                                                                               ROBOT_SETUP.moveit_namespace);
    auto move_group_ptr = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node, move_group_options);
    RCLCPP_INFO(node->get_logger(), "Initialized move group");

    move_group_ptr->setEndEffectorLink(move_group_config.ee_link);
    move_group_ptr->setPoseReferenceFrame(move_group_config.base_frame);
    move_group_ptr->setPlanningTime(move_group_config.planning_time);
    move_group_ptr->setGoalTolerance(move_group_config.position_tolerance);
    move_group_ptr->setGoalOrientationTolerance(move_group_config.orientation_tolerance);
    RCLCPP_INFO(node->get_logger(), "Set move group params");

    // Robot model used by CCA
    const affordance_util::RobotConfig cca_robot_config =
        cca_ros::CcaRos::get_planning_group_info_map(
            createNodeWithSameParameters(node, "cca_approach_exp_cca", false).get())
            .at(ROBOT_SETUP.cca_planning_group)
            .robot_config;

    // Sample starts, goals and tasks
    if (!sample_to.empty())
    {
        // The current state provides the joints outside of the planning group, e.g. the legs
        auto reference_state = move_group_ptr->getCurrentState(10.0);
        if (!reference_state)
            throw std::runtime_error("No joint states received");
        reference_state->update();

        motion_planning_exp_utils::QuerySamplingInfo sampling_info;
        sampling_info.robot = ROBOT;
        sampling_info.planning_group = PLANNING_GROUP;
        sampling_info.criteria_group = ROBOT_SETUP.criteria_group;
        sampling_info.base_frame = BASE_FRAME;
        sampling_info.ee_link = EE_LINK;
        sampling_info.seed = SAMPLING_SEED;
        if (!sample_unrestricted)
        {
            motion_planning_exp_utils::StartCriteria criteria;
            criteria.joint_margin = START_JOINT_MARGIN;
            criteria.self_clearance = START_SELF_CLEARANCE;
            criteria.self_clearance_ignored_pairs = ROBOT_SETUP.start_self_clearance_ignored_pairs;
            sampling_info.criteria = criteria;
        }
        sampling_info.manipulability_percentile = START_MANIPULABILITY_PERCENTILE;
        sampling_info.num_random_configs = NUM_RANDOM_CONFIGS;
        sampling_info.num_queries = NUM_QUERIES;
        sampling_info.box = sampling_box;
        sampling_info.rpy_bounds = rpy_bounds;
        sampling_info.ik_attempts = IK_ATTEMPTS;
        sampling_info.max_samples_per_goal = MAX_SAMPLES_PER_GOAL;

        const auto scene = std::make_shared<planning_scene::PlanningScene>(move_group_ptr->getRobotModel());
        sampling_info.sample_tasks = !sample_unrestricted;
        sampling_info.affordance_ranges = AFFORDANCE_RANGES;
        sampling_info.post_grasp_solvers = {"loop_closure", "projection"};
        sampling_info.check_post_grasp = [&](const moveit::core::RobotState &grasp_state,
                                             const motion_planning_exp_utils::Affordance &affordance) {
            return checkPostGrasp(cca_robot_config, scene, grasp_state, affordance);
        };
        sampling_info.max_ik_solutions = MAX_IK_SOLUTIONS;
        sampling_info.max_samples_per_task = MAX_SAMPLES_PER_TASK;
        motion_planning_exp_utils::writeQueries(
            motion_planning_exp_utils::sampleQueries(*scene, *reference_state, sampling_info), sample_to);
        RCLCPP_INFO(node->get_logger(), "Done. Wrote queries to %s", sample_to.c_str());
        rclcpp::shutdown();
        return 0;
    }

    // Get the queries. Each has its own start.
    const auto queries = motion_planning_exp_utils::readQueries(query_file);
    if (queries.robot != ROBOT || queries.planning_group != PLANNING_GROUP || queries.base_frame != BASE_FRAME ||
        queries.ee_link != EE_LINK)
        throw std::runtime_error("Query file is for a different robot or frames: " + query_file);
    std::vector<moveit::core::RobotStatePtr> start_states;
    std::vector<geometry_msgs::msg::Pose> poses;
    std::vector<motion_planning_exp_utils::TaskQuery> tasks;
    for (const auto &query : queries.queries)
    {
        start_states.push_back(std::make_shared<moveit::core::RobotState>(
            motion_planning_exp_utils::getStartState(move_group_ptr->getRobotModel(), queries, query)));
        poses.push_back(query.goal.pose);
        if (query.task)
            tasks.push_back(*query.task);
    }
    // The unrestricted run gets its own files, so that it does not overwrite the results of the main queries
    const auto &criteria = queries.criteria;
    const bool unrestricted = criteria.joint_margin == 0.0 && criteria.self_clearance == 0.0 &&
                              criteria.translational_manipulability == 0.0 && criteria.rotational_manipulability == 0.0;
    const std::string output_suffix = "_" + experiment + (unrestricted ? "_unrestricted" : "") + "_" + ROBOT + ".csv";
    const std::string csv_path = CSV_OUTPUT_PATH + output_suffix;
    const std::string summary_csv_path = SUMMARY_CSV_OUTPUT_PATH + output_suffix;
    const std::string threshold_summary_csv_path = THRESHOLD_SUMMARY_CSV_OUTPUT_PATH + output_suffix;
    RCLCPP_INFO(node->get_logger(), "%zu queries, %zu with a task, from %s", poses.size(), tasks.size(), query_file.c_str());

    // Planning scene used to plan and to validate the trajectories of all planners. Its current state is the start of the
    // query, which is set before each one.
    auto planning_scene = std::make_shared<planning_scene::PlanningScene>(move_group_ptr->getRobotModel());

    // MoveIt planning pipelines. OMPL uses the request adapters in the robot's MoveIt config, which are MoveIt's default
    // ones and include time parameterization. Pilz times its paths itself and has none. Solutions are not checked inside
    // the pipelines since all planners go through the same validation later.
    auto moveit_node = createNodeWithSameParameters(node, "cca_approach_exp_moveit", true);
    auto pipeline = std::make_shared<planning_pipeline::PlanningPipeline>(
        move_group_ptr->getRobotModel(), moveit_node, "ompl", "planning_plugin", "request_adapters");
    auto pilz_pipeline = std::make_shared<planning_pipeline::PlanningPipeline>(
        move_group_ptr->getRobotModel(), moveit_node, "pilz_industrial_motion_planner",
        "pilz_industrial_motion_planner/CommandPlanner", std::vector<std::string>{});
    for (const auto &p : {pipeline, pilz_pipeline})
    {
        p->displayComputedMotionPlans(VISUALIZE);
        p->checkSolutionPaths(false);
    }
    const auto display_publisher = moveit_node->create_publisher<moveit_msgs::msg::DisplayTrajectory>(
        planning_pipeline::PlanningPipeline::DISPLAY_PATH_TOPIC, 10); // For planners outside of the pipeline

    if (experiment == "full_sequence")
    {
        if (tasks.size() != start_states.size())
            throw std::runtime_error("Not every query has a task in " + query_file);
        for (const auto &p : {pipeline, pilz_pipeline})
            p->displayComputedMotionPlans(false); // Shows the full sequences instead
        runFullSequence(cca_robot_config, pipeline, pilz_pipeline, planning_scene, start_states, tasks, planner_ids,
                        csv_path, FAILURE_CAUSES_CSV_OUTPUT_PATH + output_suffix, display_publisher, node->get_logger());
        RCLCPP_INFO(node->get_logger(), "Done. Wrote results to %s", csv_path.c_str());
        rclcpp::shutdown();
        return 0;
    }

    // Open CSV file and write header
    std::ofstream csv(csv_path);
    csv << std::fixed << std::setprecision(10); // Lock in 10 decimals
    writeCSVHeader(csv, queries.joint_names, planner_ids);

    // Solved trajectories of some planners, for the figure that compares them
    std::ofstream trajectories_csv;
    if (experiment == "pose_goal")
    {
        trajectories_csv.open(TRAJECTORIES_CSV_OUTPUT_PATH + output_suffix);
        trajectories_csv << std::fixed << std::setprecision(6) << "pose_index,planner,waypoint,time,ee_x,ee_y,ee_z";
        for (const auto &name : queries.joint_names)
            trajectories_csv << "," << name;
        trajectories_csv << "\n";
    }

    // Storage for all metrics
    std::vector<std::vector<PlanningMetrics>> all_planner_metrics(planner_ids.size());
    std::vector<std::vector<PlanningMetrics>> common_success_planner_metrics(planner_ids.size());
    for (auto &metrics_vec : all_planner_metrics)
    {
        metrics_vec.resize(poses.size());
    }

    RCLCPP_INFO(node->get_logger(), "Starting planning for %zu randomly-sampled poses with %zu planners", poses.size(),
                planner_ids.size());

    // Main planning loop
    for (size_t pose_idx = 0; pose_idx < poses.size(); ++pose_idx)
    {
        const auto &pose = poses[pose_idx];
        const auto &start_state = start_states[pose_idx];
        planning_scene->setCurrentState(*start_state);
        std::vector<PlanningMetrics> current_pose_metrics;
        current_pose_metrics.reserve(planner_ids.size());

        // Visualize current pose and the box it was sampled from
        if (VISUALIZE)
        {
            const Eigen::Isometry3d T_rvt_box_frame =
                motion_planning_exp_utils::getTransform(start_state, BASE_FRAME, EE_LINK);
            const Eigen::Isometry3d T_rvt_pose_ref =
                motion_planning_exp_utils::getTransform(start_state, BASE_FRAME, BASE_FRAME);
            rviz_visual_tools_->deleteAllMarkers();
            publishBox(rviz_visual_tools_, T_rvt_box_frame, sampling_box);
            motion_planning_exp_utils::publishPose(rviz_visual_tools_, T_rvt_pose_ref, pose);
        }

        // Warm-up call of the first planner, not recorded. It would otherwise start with cold caches.
        if (planner_ids.front().starts_with("CCA"))
        {
            cca_ros::PlanningRequest cca_req = getCcaPlanningRequestBase(planner_ids.front());
            Eigen::Isometry3d canonical_pose;
            tf2::fromMsg(pose, canonical_pose);
            cca_req.task_description.goal.canonical_pose = canonical_pose.matrix();
            PlanningMetrics unused_metrics;
            moveit_msgs::msg::RobotTrajectory unused_trajectory;
            planWithCca(planning_scene, cca_robot_config, *start_state, cca_req, unused_metrics, unused_trajectory);
        }

        // Test each planner
        size_t planner_idx = 0;
        bool common_success = true;
        std::vector<std::pair<std::string, trajectory_msgs::msg::JointTrajectory>> trajectories; // Written after all planners
        for (const auto &planner_id : planner_ids)
        {
            PlanningMetrics metrics;
            metrics.success_info.success = false;
            metrics.success_info.partial_success = false;
            metrics.success_info.validation_failure = false;
            moveit_msgs::msg::RobotTrajectory robot_trajectory;

            if (planner_id.starts_with("CCA"))
            {
                // Get CCA planning request depending on the CCA planner variant
                cca_ros::PlanningRequest cca_req = getCcaPlanningRequestBase(planner_id);

                // Specify the goal
                Eigen::Isometry3d canonical_pose;
                tf2::fromMsg(pose, canonical_pose);
                cca_req.task_description.goal.canonical_pose = canonical_pose.matrix();

                // Call CCA planner
                planWithCca(planning_scene, cca_robot_config, *start_state, cca_req, metrics, robot_trajectory);

                // Plan again through cca_ros to visualize the trajectory
                if (VISUALIZE && metrics.success_info.success)
                {
                    const auto &joint_names = cca_robot_config.joint_names.robot;
                    cca_req.start_state.robot.resize(static_cast<Eigen::Index>(joint_names.size()));
                    for (size_t i = 0; i < joint_names.size(); ++i)
                        cca_req.start_state.robot[static_cast<Eigen::Index>(i)] =
                            start_state->getVariablePosition(joint_names[i]);
                    cca->run(cca_req);
                    rclcpp::sleep_for(std::chrono::seconds(
                        static_cast<int>(CCA_VISUALIZATION_TIME_SECS))); // sleep for trajectory visualization
                }
            }
            else // MoveIt planners
            {
                // Call MoveIt planners here
                if (planner_id == CARTESIAN_PATH_PLANNER_ID)
                {
                    planWithCartesianPath(planning_scene, pose, metrics, robot_trajectory);
                    if (VISUALIZE && metrics.success_info.success)
                    {
                        moveit_msgs::msg::DisplayTrajectory display;
                        moveit::core::robotStateToRobotStateMsg(*start_state, display.trajectory_start);
                        display.trajectory.push_back(robot_trajectory);
                        display_publisher->publish(display);
                    }
                }
                else
                {
                    planWithMoveIt(planner_id == PILZ_LIN_PLANNER_ID ? pilz_pipeline : pipeline, planning_scene,
                                   planner_id, pose, metrics, robot_trajectory);
                }

                // Sleep for visualization when debugging
                if (VISUALIZE && metrics.success_info.success)
                {
                    rclcpp::sleep_for(std::chrono::seconds(static_cast<int>(MOVEIT_VISUALIZATION_TIME_SECS)));
                }
            }

            if (metrics.complete)
            {
                validateTrajectory(planning_scene, *start_state, robot_trajectory, metrics);
            }
            else if (metrics.success_info.partial_success)
            {
                PlanningMetrics partial_metrics;
                partial_metrics.success_info.success = true;
                validateTrajectory(planning_scene, *start_state, robot_trajectory, partial_metrics);
                metrics.success_info.partial_success = partial_metrics.success_info.success;
                metrics.success_info.validation_failure = partial_metrics.success_info.validation_failure;
            }
            common_success = common_success && metrics.success_info.success;

            // Capture metrics here for all planners
            computeMetricsFromTrajectory(robot_trajectory, *start_state, pose, metrics); // Returns metrics by ref

            const std::string base_id = planner_id.substr(0, planner_id.find("kConfigDefault"));
            if (trajectories_csv.is_open() && metrics.success_info.success &&
                std::find(TRAJECTORY_PLANNERS.begin(), TRAJECTORY_PLANNERS.end(), base_id) != TRAJECTORY_PLANNERS.end())
            {
                trajectories.emplace_back(base_id, robot_trajectory.joint_trajectory);
            }

            all_planner_metrics[planner_idx][pose_idx] = metrics;
            current_pose_metrics.push_back(metrics);
            ++planner_idx;
        }

        // Store common success planner metrics
        if (common_success)
        {
            for (size_t planner_idx = 0; planner_idx < planner_ids.size(); ++planner_idx)
            {
                common_success_planner_metrics[planner_idx].push_back(all_planner_metrics[planner_idx][pose_idx]);
            }
        }

        // Write row to CSV
        writeCSVRow(csv, pose_idx, *start_state, queries.joint_names, pose, current_pose_metrics, common_success);
        csv.flush(); // Keep the finished rows if the run is interrupted
        for (const auto &[planner_id, trajectory] : trajectories)
        {
            moveit::core::RobotState state(*start_state);
            for (size_t i = 0; i < trajectory.points.size(); ++i)
            {
                trajectories_csv << pose_idx << "," << planner_id << "," << i << ","
                                 << rclcpp::Duration(trajectory.points[i].time_from_start).seconds();
                state.setVariablePositions(trajectory.joint_names, trajectory.points[i].positions);
                state.update();
                const Eigen::Vector3d ee =
                    (state.getGlobalLinkTransform(BASE_FRAME).inverse() * state.getGlobalLinkTransform(EE_LINK)).translation();
                trajectories_csv << "," << ee.x() << "," << ee.y() << "," << ee.z();
                for (const auto &name : queries.joint_names)
                {
                    const auto it = std::find(trajectory.joint_names.begin(), trajectory.joint_names.end(), name);
                    trajectories_csv << "," << trajectory.points[i].positions.at(it - trajectory.joint_names.begin());
                }
                trajectories_csv << "\n";
            }
        }

        RCLCPP_INFO(node->get_logger(), "Completed pose %zu/%zu", pose_idx + 1, poses.size());
    }

    // Log number of commonly successful poses
    const size_t common_success_pose_count =
        common_success_planner_metrics.empty() ? 0 : common_success_planner_metrics.front().size();
    RCLCPP_INFO(node->get_logger(), "Common-success poses: %zu/%zu", common_success_pose_count, poses.size());

    // Compute and write aggregate metrics
    std::vector<AggregateMetrics> aggregate_metrics; // Central tendencies across all successful plans for that planner
    std::vector<AggregateMetrics>
        common_success_aggregate_metrics; // Central tendencies across common successful plans for that planner. Common
                                          // success across all planners.
    for (size_t planner_idx = 0; planner_idx < planner_ids.size(); ++planner_idx)
    {
        auto agg_rates = computeAggregateRates(all_planner_metrics[planner_idx], poses.size());
        auto agg_central_tendencies = computeAggregateCentralTendencies(all_planner_metrics[planner_idx]);
        auto common_success_agg_central_tendencies =
            computeAggregateCentralTendencies(common_success_planner_metrics[planner_idx]);

        AggregateMetrics agg;
        agg.rates = agg_rates;
        agg.central_tendencies = agg_central_tendencies;
        aggregate_metrics.push_back(agg);

        AggregateMetrics common_success_agg;
        common_success_agg.rates = agg_rates; // For rates, it makes sense to look across all cases
        common_success_agg.central_tendencies =
            common_success_agg_central_tendencies; // Need to look at common success for apple-to-apple comparison
        common_success_aggregate_metrics.push_back(common_success_agg);

        RCLCPP_INFO(node->get_logger(),
                    "%s - Overall Success Rate: %.2f%%, Avg Planning Time Across Commonly Successful Cases: %.3fs",
                    planner_ids[planner_idx].c_str(), agg.rates.success_rate * 100.0,
                    common_success_agg.central_tendencies.avg_planning_time);
    }

    // From all_planner_metrics filter planning metrics with common success such that the planners meet a minimum
    // success rate threshold
    std::vector<std::vector<PlanningMetrics>> filtered_all_planner_metrics(planner_ids.size());
    const bool any_planner_qualifies =
        std::any_of(aggregate_metrics.begin(), aggregate_metrics.end(), [](const AggregateMetrics &m) {
            return m.rates.success_rate >= SUCCESS_RATE_THRESHOLD_FOR_SUMMARY;
        });
    if (any_planner_qualifies) // Ensure at least one planner meets the threshold before attempting to filter
    {
        for (size_t pose_idx = 0; pose_idx < poses.size(); ++pose_idx)
        {
            bool common_success = true;
            for (size_t i = 0; i < planner_ids.size(); ++i)
            {
                if (aggregate_metrics[i].rates.success_rate < SUCCESS_RATE_THRESHOLD_FOR_SUMMARY){
                    continue; // Skip planners that don't meet the threshold
	        }
                if (!all_planner_metrics[i][pose_idx].success_info.success)
                {
                    common_success = false;
                    break;
                }
            }
            if (common_success) // Found pose index where all planners within the success rate threshold have common success
                for (size_t i = 0; i < planner_ids.size(); ++i)
                {
                    if (aggregate_metrics[i].rates.success_rate < SUCCESS_RATE_THRESHOLD_FOR_SUMMARY){ 
			continue; // Skip planners that don't meet the threshold
		    }
                    filtered_all_planner_metrics[i].push_back(all_planner_metrics[i][pose_idx]);
                }
        }
    }

    // Compute aggregate metrics using planners that meet a minimum success rate threshold and have common successful
    // cases across those planners.
    std::vector<AggregateMetrics> threshold_aggregate_metrics;
    for (size_t planner_idx = 0; planner_idx < planner_ids.size(); ++planner_idx)
    {
        AggregateMetrics filtered_agg;
        filtered_agg.rates =
            aggregate_metrics[planner_idx].rates; // For rates, it makes sense to look across all (unfiltered) cases
        filtered_agg.central_tendencies = computeAggregateCentralTendencies(filtered_all_planner_metrics[planner_idx]);
        threshold_aggregate_metrics.push_back(filtered_agg);
    }

    // Capture common success count for summary
    const size_t threshold_common_success_pose_count =
        filtered_all_planner_metrics.empty() ? 0 : filtered_all_planner_metrics.front().size();

    writeCSVAggregates(csv, queries.joint_names.size(), aggregate_metrics); // Central tendencies across all successful plans for that planner
    csv.close();
    RCLCPP_INFO(node->get_logger(), "Done. Wrote results to %s", csv_path.c_str());

    // Write aggregate summary to separate file
    std::ofstream summary_csv(summary_csv_path);
    summary_csv << std::fixed << std::setprecision(10); // Lock in 10 decimals
    writeAggregateSummary(summary_csv, common_success_aggregate_metrics, planner_ids,
                          common_success_pose_count, poses.size());
    summary_csv.close();
    RCLCPP_INFO(node->get_logger(), "Done. Wrote summary to %s", summary_csv_path.c_str());

    // Write aggregate summary considering only planners that meet a minimum success-rate threshold
    std::ofstream threshold_summary_csv(threshold_summary_csv_path);
    threshold_summary_csv << std::fixed << std::setprecision(10);
    writeThresholdAggregateSummary(threshold_summary_csv, threshold_aggregate_metrics, planner_ids,
                                   threshold_common_success_pose_count, poses.size(),
                                   SUCCESS_RATE_THRESHOLD_FOR_SUMMARY);
    threshold_summary_csv.close();
    RCLCPP_INFO(node->get_logger(), "Done. Wrote threshold summary to %s", threshold_summary_csv_path.c_str());

    rclcpp::shutdown();
    return 0;
}
