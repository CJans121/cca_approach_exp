/*************************************/
// Author: Crasun Jans
// Description: This node is meant to quickly compute planning times (avg +- std_dev) for tasks performed for the CCA Approch Motion paper.
/*************************************/

#include "rclcpp/rclcpp.hpp"
#include <Eigen/Core>
#include <affordance_util/affordance_util.hpp>
#include <cc_affordance_planner/cc_affordance_planner.hpp>
#include <cc_affordance_planner/cc_affordance_planner_interface.hpp>
#include <cca_ros/cca_ros.hpp>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <stdexcept>
#include <thread>

// A real-robot task. Only the arm moves (the second stage of the robot runs). The robot runs also had a gripper goal, which is
// not set here, as for the times in the draft.
struct Task
{
    std::string name;
    int app_traj_density; // Approach waypoints
    int aff_traj_density; // Post-grasp waypoints
    Eigen::VectorXd start_config;
    affordance_util::ScrewType aff_type;
    Eigen::Vector3d aff_axis;
    Eigen::Vector3d aff_location;
    Eigen::Matrix4d affordative_pose;
    double app_aff_goal; // theta_grasp
    double aff_goal;
    affordance_util::VirtualScrewOrder vir_screw_order;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto cca = std::make_shared<cca_ros::CcaRos>("cca_ros", rclcpp::NodeOptions{});
    auto node = cca->get_node();

    // Spin the node in a background thread to handle ROS communication.
    // std::jthread automatically joins on destruction, ensuring clean shutdown.
    std::jthread spinner_thread([node]() { rclcpp::spin(node); });

    ///------------------------------------------------------------------///
    // Experiment task parameters
    // Common parameters
    const int                            NUM_RUNS                = 21;
    const int                            IK_MAX_ITR              = 50000; // Projection
    const int                            LOOP_CLOSURE_IK_MAX_ITR = 200;
    const std::string                    PLANNING_GROUP          = "arm";

    // Tasks. vir_screw_order is the end-effector rotation left free after the grasp, as in the logged robot runs in data/.
    const std::vector<Task> TASKS = {
        {.name = "Closing door",
         .app_traj_density = 20,
         .aff_traj_density = 10,
         .start_config = (Eigen::VectorXd(6) << -0.75114,-2.34374,2.36144,0.08713,-0.07973,-0.05608).finished(),
         .aff_type = affordance_util::ScrewType::ROTATION,
         .aff_axis = Eigen::Vector3d(0.00603926, 0.00209827, -0.99998),
         .aff_location = Eigen::Vector3d(0.0849273, -0.823571, -0.154015),
         .affordative_pose = (Eigen::Matrix4d() <<
             0.9969, -0.0787, -0.0060,  0.3250,
             0.0787,  0.9969, -0.0021,  0.0067,
             0.0062,  0.0016,  1.0000,  0.2810,
             0.0000,  0.0000,  0.0000,  1.0000
         ).finished(),
         .app_aff_goal = 0.523599,
         .aff_goal = -0.523599,
         .vir_screw_order = affordance_util::VirtualScrewOrder::XYZ},
        {.name = "Opening cabinet",
         .app_traj_density = 15,
         .aff_traj_density = 15,
         .start_config = (Eigen::VectorXd(6) << -0.03195,-2.63873,2.81011,0.01734,-0.26147,-0.02039).finished(),
         .aff_type = affordance_util::ScrewType::ROTATION,
         .aff_axis = Eigen::Vector3d(0.0286519, 0.00630445, -0.99957),
         .aff_location = Eigen::Vector3d(0.868194, -0.373775, -0.106979),
         .affordative_pose = (Eigen::Matrix4d() <<
             0.9995,  0.0287,  0.0112,  0.8243,
            -0.0114,  0.0063,  0.9999,  0.1097,
             0.0286, -0.9996,  0.0066, -0.1560,
             0.0000,  0.0000,  0.0000,  1.0000
         ).finished(),
         .app_aff_goal = 0,
         .aff_goal = -M_PI / 3.0,
         .vir_screw_order = affordance_util::VirtualScrewOrder::NONE},
        {.name = "Closing drawer",
         .app_traj_density = 15,
         .aff_traj_density = 15,
         .start_config = (Eigen::VectorXd(6) << -0.02068,-2.37035,2.73103,0.18964,-0.33590,0.09304).finished(),
         .aff_type = affordance_util::ScrewType::TRANSLATION,
         .aff_axis = Eigen::Vector3d(0.758769, 0.651318, 0.00734249),
         .aff_location = Eigen::Vector3d(0.956697, 0.0671477, -0.116664),
         .affordative_pose = (Eigen::Matrix4d() <<
             0.0102,  0.0760,  0.9971,  0.7925,
            -0.0006,  0.9971, -0.0760,  0.1787,
            -0.9999,  0.0001,  0.0103,  0.0340,
             0.0000,  0.0000,  0.0000,  1.0000
         ).finished(),
         .app_aff_goal = -0.23,
         .aff_goal = 0.23,
         .vir_screw_order = affordance_util::VirtualScrewOrder::XYZ},
        {.name = "Opening drawer",
         .app_traj_density = 15,
         .aff_traj_density = 15,
         .start_config = (Eigen::VectorXd(6) << -0.02985,-2.64005,2.81179,0.01820,-0.26414,-0.02029).finished(),
         .aff_type = affordance_util::ScrewType::TRANSLATION,
         .aff_axis = Eigen::Vector3d(0.737507, -0.675339, 0.000865602),
         .aff_location = Eigen::Vector3d(0.719178, -0.284754, -0.109943),
         .affordative_pose = (Eigen::Matrix4d() <<
             0.7375,  0.6753,  0.0009,  0.8791,
            -0.6753,  0.7375,  0.0023, -0.0347,
             0.0009, -0.0023,  1.0000,  0.0417,
             0.0000,  0.0000,  0.0000,  1.0000
         ).finished(),
         .app_aff_goal = 0,
         .aff_goal = -0.45,
         .vir_screw_order = affordance_util::VirtualScrewOrder::NONE},
        {.name = "Turning valve",
         .app_traj_density = 20,
         .aff_traj_density = 30,
         .start_config = (Eigen::VectorXd(6) << -0.03046,-2.63796,2.78879,0.01772,-0.25286,-0.02290).finished(),
         .aff_type = affordance_util::ScrewType::ROTATION,
         .aff_axis = Eigen::Vector3d(1, 0, 0),
         .aff_location = Eigen::Vector3d(0.681068, 0.0689054, 0.248743),
         .affordative_pose = (Eigen::Matrix4d() <<
             0.9937, -0.0900, -0.0667,  0.6904,
             0.0690,  0.0225,  0.9974, -0.0704,
            -0.0882, -0.9957,  0.0285,  0.2448,
             0.0000,  0.0000,  0.0000,  1.0000
         ).finished(),
         .app_aff_goal = -1.5708,
         .aff_goal = (3.0 / 2.0) * M_PI,
         .vir_screw_order = affordance_util::VirtualScrewOrder::YZ}};

    // IK solvers to run: projection is the one of the draft, loop_closure is LC-IK
    const auto solvers = node->declare_parameter<std::vector<std::string>>("solvers", {"projection", "loop_closure"});

    // Output: the time of each run, and the robot joints at each waypoint of the last run
    std::ofstream times_csv("/tmp/real_tasks_times.csv"), paths_csv("/tmp/real_tasks_paths.csv");
    times_csv << "solver,task,trial,success,planning_time,approach_waypoints,post_grasp_waypoints\n";
    paths_csv << "solver,task,waypoint,shoulder_yaw,shoulder_pitch,elbow_pitch,elbow_roll,wrist_pitch,wrist_roll\n" << std::setprecision(10);

    for (const auto &solver : solvers)
    for (const auto &task : TASKS)
    {
    // Base request
    cca_ros::PlanningRequest base_req;
    if (solver == "loop_closure")
    {
        base_req.planner_config.ik_formulation = cc_affordance_planner::IkFormulation::LOOP_CLOSURE;
        base_req.planner_config.update_method  = cc_affordance_planner::UpdateMethod::INVERSE;
        base_req.planner_config.ik_max_itr     = LOOP_CLOSURE_IK_MAX_ITR;
    }
    else if (solver == "projection")
    {
        base_req.planner_config.ik_max_itr = IK_MAX_ITR;
    }
    else
    {
        throw std::invalid_argument("Unknown solver: " + solver);
    }
    base_req.planning_group            = PLANNING_GROUP;

    // Affordance info
    affordance_util::ScrewInfo aff_info;
    aff_info.type     = task.aff_type;
    aff_info.axis     = task.aff_axis;
    aff_info.location = task.aff_location;

    // Approach request
    cca_ros::PlanningRequest approach_req                        = base_req;
    approach_req.start_state.robot = task.start_config;
    approach_req.task_description                                = cc_affordance_planner::TaskDescription(cc_affordance_planner::PlanningType::APPROACH);
    approach_req.task_description.gripper_goal_type              = affordance_util::GripperGoalType::CONTINUOUS;
    approach_req.task_description.trajectory_density             = task.app_traj_density;
    approach_req.task_description.affordance_info                = aff_info;
    approach_req.task_description.goal.canonical_pose            = task.affordative_pose;
    approach_req.task_description.goal.affordance                = task.app_aff_goal;

    // Affordance request
    cca_ros::PlanningRequest aff_req                             = base_req;
    aff_req.task_description                                     = cc_affordance_planner::TaskDescription(cc_affordance_planner::PlanningType::AFFORDANCE);
    aff_req.task_description.vir_screw_order                     = task.vir_screw_order;
    aff_req.task_description.gripper_goal_type                   = affordance_util::GripperGoalType::CONSTANT;
    aff_req.task_description.trajectory_density                  = task.aff_traj_density;
    aff_req.task_description.affordance_info                     = aff_info;
    aff_req.task_description.goal.affordance                     = task.aff_goal;

    // Combine the requests for multi-task planning
    std::vector<cca_ros::PlanningRequest> planning_requests{approach_req, aff_req};

    // Call the planner NUM_RUNS times and compute the average and standard deviation of planning times
    // The planning time is cca_ros's: the IK of both motions, plus the check of joint limits and collisions at each waypoint by the
    // validation service if the trajectory passes it
    std::vector<double> planning_times;
    std::vector<Eigen::VectorXd> path;
    for (int i = 0; i < NUM_RUNS; ++i)
    {
        cca_ros::PlanningResponse response = cca->plan(planning_requests);
        double planning_time = std::chrono::duration<double>(response.result.cca_result.planning_time).count();
        if (i>0){ // Ignore the first run since it can be an outlier due to initialization overhead (?)
        planning_times.push_back(planning_time);
        times_csv << solver << "," << task.name << "," << i << "," << response.result.success << "," << planning_time << ","
                  << task.app_traj_density << "," << task.aff_traj_density << "\n";}
        path = response.result.cca_result.joint_trajectory; // Also filled in if the validation fails
        RCLCPP_INFO(node->get_logger(), "Run %d: Planning time = %.6f seconds", i + 1, planning_time);
    }
    for (size_t i = 0; i < path.size(); ++i)
    {
        paths_csv << solver << "," << task.name << "," << i;
        for (Eigen::Index j = 0; j < task.start_config.size(); ++j)
            paths_csv << "," << path[i][j];
        paths_csv << "\n";
    }
    RCLCPP_INFO(node->get_logger(), "%s, %s", task.name.c_str(), solver.c_str());
    // Compute average and standard deviation of planning times
    const double n = static_cast<double>(planning_times.size());

    // Compute mean    
    double sum = std::accumulate(planning_times.begin(), planning_times.end(), 0.0);
    double mean = sum / n;
    
    // Compute sample standard deviation 
    double sq_diff_sum = std::accumulate(planning_times.begin(), planning_times.end(), 0.0,
        [mean](double acc, double x) {
            double diff = x - mean;
            return acc + (diff * diff);
        });
    
    // Use n - 1 for Sample Standard Deviation (Excel's STDEV.S)
    double stdev = std::sqrt(sq_diff_sum / (n - 1.0));
    RCLCPP_INFO(node->get_logger(), "Average planning time = %.6f seconds", mean);
    RCLCPP_INFO(node->get_logger(), "Standard deviation of planning time = %.6f seconds", stdev);
    RCLCPP_INFO(node->get_logger(), "Standard deviation is %.2f%% of the mean", (stdev / mean) * 100.0);
    }
    ///------------------------------------------------------------------///

    rclcpp::shutdown();
    return 0;
}
