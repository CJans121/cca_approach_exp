///////////////////////////////////////////////////////////////////////////////
// @file      demo_task_to_req.hpp
// @brief     Conversion utilities for DemoTask to CCA planning request.
// @details   Defines the DemoTask enum and the DemoTaskToReq class for
//            mapping high-level CCA Approach Demo task to CCA planning
//            request.
// @author    Janak Panthi (Crasun Jans)
// @date      Fall 2025
// @copyright (c) Cca Approach Demo Project
///////////////////////////////////////////////////////////////////////////////

#ifndef DEMO_TASK_TO_REQ_HPP
#define DEMO_TASK_TO_REQ_HPP

#include <Eigen/Dense>
#include <affordance_util/affordance_util.hpp>
#include <cca_ros/cca_ros.hpp>
#include <cca_ros_behavior_util/cca_ros_behavior_util.hpp>
#include <behaviortree_cpp/action_node.h>

namespace cca_approach_demo
{

/**
 * @enum DemoTask
 * @brief Enumerates high-level bottle manipulation task for the robot.
 */
enum class DemoTask
{
UP,
TURN,
APPROACH_WITH_WHOLE_BODY,
APPROACH_WITH_ARM,
CLOSE_DOOR
};

enum class DemoTasks
{
START_POSE,
WHOLE_BODY,
ARM
};

/**
 * @class DemoTaskToReq
 * @brief Converts DemoTask enum value to CCA planning request.
 * @details Specializes EnumToReq for DemoTask, providing logic to map
 *          each task to a vector of CCA planning request for execution.
 */
class DemoTaskToReq : public cca_ros_behavior_util::EnumToReq<DemoTask>
{
  public:
    /**
     * @brief Constructor.
     * @param name   Name of the behavior tree node.
     * @param config Behavior tree node configuration.
     */
    explicit DemoTaskToReq(const std::string &name, const BT::NodeConfig &config);

    /**
     * @brief Converts a DemoTask enum value to a CCA planning request.
     * @param demo_task_name The DemoTask enum value to convert.
     * @return Shared pointer to a cca_ros::PlanningRequest object.
     */
    std::shared_ptr<cca_ros::PlanningRequest> toOutput(const DemoTask &demo_task_name) override;

private:
    std::shared_ptr<cca_ros::PlanningRequest> base_req_{nullptr}; ///< Base planning request template for all tasks.
    affordance_util::ScrewInfoFrom affordance_info_from_; ///< Affordance info from for closing door.
    affordance_util::PoseFrom canonical_pose_from_; ///< Canonical pose info encoding door grasp info.
    static constexpr int IK_MAX_ITR_ = 50000; ///< Maximum IK iterations for all tasks.
    static constexpr double GRIPPER_OPEN_ = -M_PI/2.0;  /// radians, fully open
    static constexpr double GRIPPER_HALFWAY_OPEN_ = GRIPPER_OPEN_/2.0; /// radians, halfway open
    static constexpr double GRIPPER_CLOSE_ = 0.0; /// radians, fully closed
    static constexpr double INCHES_TO_METERS_ = 0.0254; ///< Conversion factor from inches to meters.
    static constexpr std::string_view AFF_FRAME_NAME_ = "affordance_frame"; ///< Affordance tag frame name.
    static const Eigen::Vector3d AFF_TRANS_OFFSET_INCHES_; ///< Tag to affordance translation offset in inches.
    static const Eigen::Isometry3d AFF_POST_TRANSFORM_; ///< Affordance post transform for all tasks.
    static constexpr std::string_view CAN_FRAME_NAME_ = "affordance_frame"; ///< Canonical pose tag frame name.
    static const Eigen::Vector3d CAN_TRANS_OFFSET_INCHES_; ///< Tag to canonical pose translation offset in inches.
    static const Eigen::Matrix3d CAN_ROT_OFFSET_; ///< Tag to canonical pose rotational offset.
    static const Eigen::Isometry3d CAN_POST_TRANSFORM_; ///< Canonical pose post transform for all tasks.
    static constexpr double FROM_DOOR_CLOSE_ = -90.0 * M_PI/180; ///< How many radians from the door-close position.
    static constexpr double TO_DOOR_CLOSE_ =  360.0 * M_PI/180; ///< How many radians to the door-close position.
    static constexpr double WHOLE_BODY_TRAJ_TIME_DELTA_ = 0.3; ///< Time delta for trajectory waypoints for whole-body tasks.
    static constexpr double ARM_TRAJ_TIME_DELTA_ = 0.2; ///< Time delta for trajectory waypoints for whole-body tasks.
    static constexpr double ARM_AFF_TRAJ_TIME_DELTA_ = 0.3; ///< Time delta for trajectory waypoints for whole-body tasks.
    static constexpr int ARM_AFF_TRAJ_DENSITY_ = 40; ///< Number of points in the arm joint trajectory.
    static constexpr int WHOLE_BODY_TRAJ_DENSITY_ = 10; ///< Number of points in the whole-body joint trajectory.
    static constexpr int ARM_TRAJ_DENSITY_ = 15; ///< Number of points in the arm joint trajectory.
    static constexpr affordance_util::ScrewType DOOR_AFFORDANCE_TYPE_ = affordance_util::ScrewType::ROTATION; ///< Affordance type for all tasks.
    static const Eigen::Vector3d VALVE_REF_FRAME_AFF_AXIS_;
    static const Eigen::Vector3d VALVE_CENTER_TO_AFF_POSE_TRANS_;


};

class DemoTasksToReqs : public cca_ros_behavior_util::EnumToReqs<DemoTasks>
{
  public:
    /**
     * @brief Constructor.
     * @param name   Name of the behavior tree node.
     * @param config Behavior tree node configuration.
     */
    explicit DemoTasksToReqs(const std::string &name, const BT::NodeConfig &config);

    /**
     * @brief Converts a DemoTasks enum value to a vector of CCA planning request.
     * @param demo_tasks_name The DemoTasks enum value to convert.
     * @return Shared pointer to a std::vector<cca_ros::PlanningRequest> object.
     */
    std::shared_ptr<std::vector<cca_ros::PlanningRequest>> toOutput(const DemoTasks &demo_tasks_name) override;
  private:

  std::shared_ptr<cca_approach_demo::DemoTaskToReq> demo_task_to_req_; ///< Instance of DemoTaskToReq for individual task conversions
};

} // namespace cca_approach_demo

#endif // DEMO_TASK_TO_REQ_HPP
