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
#include <stdexcept>
#include <thread>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<cca_ros::CcaRos>("cca_ros", rclcpp::NodeOptions{});

    // Spin the node in a background thread to handle ROS communication.
    // std::jthread automatically joins on destruction, ensuring clean shutdown.
    std::jthread spinner_thread([node]() { rclcpp::spin(node); });

    ///------------------------------------------------------------------///
    // Experiment task parameters
    // Common parameters
    const int                            NUM_RUNS                = 21;
    const int                            IK_MAX_ITR              = 50000;
    const std::string                    PLANNING_GROUP          = "arm";

    // Door closing
    // const int                            APP_TRAJ_DENSITY   = 20; 
    // const int                            AFF_TRAJ_DENSITY   = 10; 
    // Eigen::VectorXd START_CONFIG(6);
    // START_CONFIG << -0.75114,-2.34374,2.36144,0.08713,-0.07973,-0.05608; 
    // const affordance_util::ScrewType     AFF_TYPE                = affordance_util::ScrewType::ROTATION;
    // const Eigen::Vector3d                AFF_AXIS                = Eigen::Vector3d(0.00603926, 0.00209827, -0.99998);
    // const Eigen::Vector3d                AFF_LOCATION            = Eigen::Vector3d(0.0849273, -0.823571, -0.154015);
    // const Eigen::Matrix4d AFFORDATIVE_POSE = (Eigen::Matrix4d() <<
    //          0.9969, -0.0787, -0.0060,  0.3250,
    //          0.0787,  0.9969, -0.0021,  0.0067,
    //          0.0062,  0.0016,  1.0000,  0.2810,
    //          0.0000,  0.0000,  0.0000,  1.0000
    //     ).finished();
    // const double                         APP_AFF_GOAL       = 0.523599;
    // const double                         AFF_GOAL           = -0.523599;

    // Cabinet opening
    // const int                            APP_TRAJ_DENSITY   = 15; 
    // const int                            AFF_TRAJ_DENSITY   = 15; 
    // Eigen::VectorXd START_CONFIG(6);
    // START_CONFIG << -0.03195,-2.63873,2.81011,0.01734,-0.26147,-0.02039; 
    // const affordance_util::ScrewType     AFF_TYPE                = affordance_util::ScrewType::ROTATION;
    // const Eigen::Vector3d                AFF_AXIS                = Eigen::Vector3d(0.0286519, 0.00630445, -0.99957);
    // const Eigen::Vector3d                AFF_LOCATION            = Eigen::Vector3d(0.868194, -0.373775, -0.106979);
    // const Eigen::Matrix4d AFFORDATIVE_POSE = (Eigen::Matrix4d() <<
    //          0.9995,  0.0287,  0.0112,  0.8243,
    //         -0.0114,  0.0063,  0.9999,  0.1097,
    //          0.0286, -0.9996,  0.0066, -0.1560,
    //          0.0000,  0.0000,  0.0000,  1.0000
    //     ).finished();
    // const double                         APP_AFF_GOAL       = 0;
    // const double                         AFF_GOAL           = - M_PI/3.0;

    // Drawer closing
    // const int                            APP_TRAJ_DENSITY   = 15; 
    // const int                            AFF_TRAJ_DENSITY   = 15; 
    // Eigen::VectorXd START_CONFIG(6);
    // START_CONFIG << -0.02068,-2.37035,2.73103,0.18964,-0.33590,0.09304; 
    // const affordance_util::ScrewType     AFF_TYPE                = affordance_util::ScrewType::TRANSLATION;
    // const Eigen::Vector3d                AFF_AXIS                = Eigen::Vector3d(0.758769, 0.651318, 0.00734249);
    // const Eigen::Vector3d                AFF_LOCATION            = Eigen::Vector3d(0.956697, 0.0671477, -0.116664);
    // const Eigen::Matrix4d AFFORDATIVE_POSE = (Eigen::Matrix4d() <<
    //          0.0102,  0.0760,  0.9971,  0.7925,
    //         -0.0006,  0.9971, -0.0760,  0.1787,
    //         -0.9999,  0.0001,  0.0103,  0.0340,
    //          0.0000,  0.0000,  0.0000,  1.0000
    //     ).finished();
    // const double                         APP_AFF_GOAL       = -0.23;
    // const double                         AFF_GOAL           = 0.23;

    // Drawer opening
    // const int                            APP_TRAJ_DENSITY   = 15; 
    // const int                            AFF_TRAJ_DENSITY   = 15; 
    // Eigen::VectorXd START_CONFIG(6);
    // START_CONFIG << -0.02985,-2.64005,2.81179,0.01820,-0.26414,-0.02029; 
    // const affordance_util::ScrewType     AFF_TYPE                = affordance_util::ScrewType::TRANSLATION;
    // const Eigen::Vector3d                AFF_AXIS                = Eigen::Vector3d(0.737507, -0.675339, 0.000865602);
    // const Eigen::Vector3d                AFF_LOCATION            = Eigen::Vector3d(0.719178, -0.284754, -0.109943);
    // const Eigen::Matrix4d AFFORDATIVE_POSE = (Eigen::Matrix4d() <<
    //          0.7375,  0.6753,  0.0009,  0.8791,
    //         -0.6753,  0.7375,  0.0023, -0.0347,
    //          0.0009, -0.0023,  1.0000,  0.0417,
    //          0.0000,  0.0000,  0.0000,  1.0000
    //     ).finished();
    // const double                         APP_AFF_GOAL       = 0;
    // const double                         AFF_GOAL           = -0.45;

    // Valve opening
    const int                            APP_TRAJ_DENSITY   = 20; 
    const int                            AFF_TRAJ_DENSITY   = 30; 
    Eigen::VectorXd START_CONFIG(6);
    START_CONFIG << -0.03046,-2.63796,2.78879,0.01772,-0.25286,-0.02290; 
    const affordance_util::ScrewType     AFF_TYPE                = affordance_util::ScrewType::ROTATION;
    const Eigen::Vector3d                AFF_AXIS                = Eigen::Vector3d(1, 0, 0);
    const Eigen::Vector3d                AFF_LOCATION            = Eigen::Vector3d(0.681068, 0.0689054, 0.248743);
    const Eigen::Matrix4d AFFORDATIVE_POSE = (Eigen::Matrix4d() <<
             0.9937, -0.0900, -0.0667,  0.6904,
             0.0690,  0.0225,  0.9974, -0.0704,
            -0.0882, -0.9957,  0.0285,  0.2448,
             0.0000,  0.0000,  0.0000,  1.0000
        ).finished();
    const double                         APP_AFF_GOAL       = -1.5708;
    const double                         AFF_GOAL           = (3.0 / 2.0) * M_PI;

    // Base request
    cca_ros::PlanningRequest base_req;
    base_req.planner_config.ik_max_itr = IK_MAX_ITR;
    base_req.planning_group            = PLANNING_GROUP;

    // Affordance info
    affordance_util::ScrewInfo aff_info;
    aff_info.type     = AFF_TYPE;
    aff_info.axis     = AFF_AXIS;
    aff_info.location = AFF_LOCATION;

    // Approach request
    cca_ros::PlanningRequest approach_req                        = base_req;
    approach_req.start_state.robot = START_CONFIG;
    approach_req.task_description                                = cc_affordance_planner::TaskDescription(cc_affordance_planner::PlanningType::APPROACH);
    approach_req.task_description.gripper_goal_type              = affordance_util::GripperGoalType::CONTINUOUS;
    approach_req.task_description.trajectory_density             = APP_TRAJ_DENSITY;
    approach_req.task_description.affordance_info                = aff_info;
    approach_req.task_description.goal.canonical_pose            = AFFORDATIVE_POSE;
    approach_req.task_description.goal.affordance                = APP_AFF_GOAL;

    // Affordance request
    cca_ros::PlanningRequest aff_req                             = base_req;
    aff_req.task_description                                     = cc_affordance_planner::TaskDescription(cc_affordance_planner::PlanningType::AFFORDANCE);
    // aff_req.task_description.vir_screw_order                     = affordance_util::VirtualScrewOrder::NONE; // Drawer opening
    // aff_req.task_description.vir_screw_order                     = affordance_util::VirtualScrewOrder::NONE; // Cabinet opening
    // aff_req.task_description.vir_screw_order                     = affordance_util::VirtualScrewOrder::YZ; // Valve turn
    aff_req.task_description.gripper_goal_type                   = affordance_util::GripperGoalType::CONSTANT;
    aff_req.task_description.trajectory_density                  = AFF_TRAJ_DENSITY;
    aff_req.task_description.affordance_info                     = aff_info;
    aff_req.task_description.goal.affordance                     = AFF_GOAL;

    // Combine the requests for multi-task planning
    std::vector<cca_ros::PlanningRequest> planning_requests{approach_req, aff_req};

    // Call the planner NUM_RUNS times and compute the average and standard deviation of planning times
    std::vector<double> planning_times;
    for (int i = 0; i < NUM_RUNS; ++i)
    {
        cca_ros::PlanningResponse response = node->plan(planning_requests);
        double planning_time = std::chrono::duration<double>(response.result.cca_result.planning_time).count();
        if (i>0){ // Ignore the first run since it can be an outlier due to initialization overhead (?)
        planning_times.push_back(planning_time);}
        RCLCPP_INFO(node->get_logger(), "Run %d: Planning time = %.6f seconds", i + 1, planning_time);
    }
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
    ///------------------------------------------------------------------///

    rclcpp::shutdown();
    return 0;
}
