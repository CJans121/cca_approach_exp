///////////////////////////////////////////////////////////////////////////////
// @file      demo_tasks_to_reqs.hpp
// @brief     Conversion utilities for DemoTasks to CCA planning requests.
// @details   Defines the DemoTasks enum and the GetDemoTasks class for
//            mapping high-level CCA Approach Demo tasks to CCA planning
//            requests.
// @author    Janak Panthi (Crasun Jans)
// @date      Fall 2025
// @copyright (c) Cca Approach Demo Project
///////////////////////////////////////////////////////////////////////////////

#ifndef GET_DEMO_TASKS_HPP
#define GET_DEMO_TASKS_HPP

#include <cca_ros/cca_ros.hpp>
#include <cca_ros_behavior/cca_ros_behavior_util.hpp>
#include <behaviortree_cpp/action_node.h>

namespace cca_approach_demo
{

/**
 * @enum DemoTasks
 * @brief Enumerates high-level bottle manipulation tasks for the robot.
 */
enum class DemoTasks
{
APPROACH_WITH_WHOLE_BODY,
APPROACH_WITH_ARM,
TURN_DOOR
};

/**
 * @class GetDemoTasks
 * @brief Converts DemoTasks enum values to CCA planning requests.
 * @details Specializes EnumToReqs for DemoTasks, providing logic to map
 *          each task to a vector of CCA planning requests for execution.
 */
class GetDemoTasks : public cca_ros_behavior::EnumToReqs<DemoTasks>
{
  public:
    /**
     * @brief Constructor.
     * @param name   Name of the behavior tree node.
     * @param config Behavior tree node configuration.
     */
    explicit GetDemoTasks(const std::string &name, const BT::NodeConfig &config);

    /**
     * @brief Converts a DemoTasks enum value to a vector of planning requests.
     * @param bottle_tasks_name The DemoTasks enum value to convert.
     * @return Shared pointer to a vector of corresponding
     * cca_ros::PlanningRequest objects.
     */
    std::shared_ptr<std::vector<cca_ros::PlanningRequest>> toOutput(const DemoTasks &bottle_tasks_name) override;

};

} // namespace cca_approach_demo

#endif // GET_DEMO_TASKS_HPP
