#include "cca_approach_demo/get_demo_tasks.hpp"

namespace cca_approach_demo {

GetDemoTasks::GetDemoTasks(const std::string &name,
                                     const BT::NodeConfig &config)
    : cca_ros_behavior::EnumToReqs<DemoTasks>(name, config),
      bottle_task_to_req_(std::make_shared<BottleTaskToReq>(name, config)) {}

std::shared_ptr<std::vector<cca_ros::PlanningRequest>>
GetDemoTasks::toOutput(const DemoTasks &demo_task_name) {
  auto reqs = std::make_shared<std::vector<cca_ros::PlanningRequest>>();

  switch (bottle_task_name) {
  case DemoTasks::GET_TO:
    break;

  case DemoTasks::PICKUP_AND_CARRY_TO_DRINKSTATION:
    break;

  case DemoTasks::POUR_AND_UPRIGHT:
    break;

  case DemoTasks::RETURN_BOTTLE:
    break;

  case DemoTasks::RETURN_ROBOT:
    break;

  default:
    throw std::invalid_argument("Unknown DemoTasks value");
  }
  return reqs;
}

} // namespace cca_approach_demo
