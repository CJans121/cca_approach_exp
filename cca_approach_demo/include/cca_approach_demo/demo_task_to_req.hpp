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

#include <cca_ros/cca_ros.hpp>
#include <cca_ros_behavior/cca_ros_behavior_util.hpp>
#include <behaviortree_cpp/action_node.h>

namespace cca_approach_demo
{

/**
 * @enum DemoTask
 * @brief Enumerates high-level bottle manipulation task for the robot.
 */
enum class DemoTask
{
APPROACH_WITH_WHOLE_BODY,
APPROACH_WITH_ARM,
TURN_DOOR
};

/**
 * @class DemoTaskToReq
 * @brief Converts DemoTask enum value to CCA planning request.
 * @details Specializes EnumToReq for DemoTask, providing logic to map
 *          each task to a vector of CCA planning request for execution.
 */
class DemoTaskToReq : public cca_ros_behavior::EnumToReq<DemoTask>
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
     * @return Shared pointer to a vector of corresponding
     * cca_ros::PlanningRequest objects.
     */
    std::shared_ptr<std::vector<cca_ros::PlanningRequest>> toOutput(const DemoTask &demo_task_name) override;

};

} // namespace cca_approach_demo

#endif // DEMO_TASK_TO_REQ_HPP
