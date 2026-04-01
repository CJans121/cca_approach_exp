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
    // General constants for testing
    const int                            NUM_RUNS                = 5;
    const int                            IK_MAX_ITR              = 50000;
    const std::string                    PLANNING_GROUP          = "arm";

    // Approach constants
    const int                            APP_TRAJ_DENSITY   = 30;
    const double                         APP_TRAJ_TIME_DELTA= 0.2;
    const double                         APP_AFF_GOAL       = 0.0;

    // Affordance constants
    const int                            AFF_TRAJ_DENSITY        = 30;
    const double                         AFF_TRAJ_TIME_DELTA     = 0.2;
    const double                         AFF_GOAL                = 0.0;

    // Affordance info constants
    const affordance_util::ScrewType     AFF_TYPE                = affordance_util::ScrewType::ROTATION;
    const Eigen::Vector3d                AFF_AXIS                = affordance_util::axis_to_vec(affordance_util::Axis::Z);
    const Eigen::Vector3d                AFF_LOCATION            = affordance_util::axis_to_vec(affordance_util::Axis::ORIGIN);
    const Eigen::Matrix4d                AFFORDATIVE_POSE        = [](){
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.translation()     = Eigen::Vector3d(0.0, 0.0, 0.0);
        T.linear()          = Eigen::Matrix3d::Identity();
        return T.matrix();
    }();

    // Start config -- READY pose
    Eigen::VectorXd START_CONFIG(6);
    START_CONFIG << -0.000362396240234375,
                   -0.899552583694458,
                    1.8030341863632202,
                    0.007572650909423828,
                   -0.8988518714904785,
                   -0.0024976730346679688;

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
    approach_req.time_step.robot                                 = APP_TRAJ_TIME_DELTA;
    approach_req.task_description                                = cc_affordance_planner::TaskDescription(cc_affordance_planner::PlanningType::APPROACH);
    approach_req.task_description.gripper_goal_type              = cc_affordance_planner::GripperGoalType::CONTINUOUS;
    approach_req.task_description.trajectory_density             = APP_TRAJ_DENSITY;
    approach_req.task_description.affordance_info                = aff_info;
    approach_req.task_description.canonical_pose                 = AFFORDATIVE_POSE;
    approach_req.task_description.goal.affordance                = APP_AFF_GOAL;

    // Affordance request
    cca_ros::PlanningRequest aff_req                             = base_req;
    aff_req.time_step.robot                                      = AFF_TRAJ_TIME_DELTA;
    aff_req.task_description                                     = cc_affordance_planner::TaskDescription(cc_affordance_planner::PlanningType::AFFORDANCE);
    aff_req.task_description.gripper_goal_type                   = cc_affordance_planner::GripperGoalType::CONSTANT;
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
        double planning_time = std::chrono::duration<double>(response.result.planning_time).count();
        planning_times.push_back(planning_time);
        RCLCPP_INFO(node->get_logger(), "Run %d: Planning time = %.4f seconds", i + 1, planning_time);
    }
    // Compute average and standard deviation of planning times
    const double n = static_cast<double>(planning_times.size());
    double sum = std::accumulate(planning_times.begin(), planning_times.end(), 0.0);
    double mean = sum / n;
    double sq_sum = std::inner_product(planning_times.begin(), planning_times.end(), planning_times.begin(), 0.0);
    double stdev = std::sqrt(sq_sum / n - mean * mean);
    RCLCPP_INFO(node->get_logger(), "Average planning time = %.4f seconds", mean);
    RCLCPP_INFO(node->get_logger(), "Standard deviation of planning time = %.4f seconds", stdev);
    ///------------------------------------------------------------------///

    rclcpp::shutdown();
    return 0;
}
