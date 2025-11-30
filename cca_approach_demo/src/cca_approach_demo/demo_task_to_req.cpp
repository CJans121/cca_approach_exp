#include "cca_approach_demo/demo_task_to_req.hpp"

namespace cca_approach_demo {

DemoTaskToReq::DemoTaskToReq(const std::string &name,
                                     const BT::NodeConfig &config)
    : cca_ros_behavior::EnumToReq<DemoTask>(name, config),
      bottle_task_to_req_(std::make_shared<BottleTaskToReq>(name, config)) {}

std::shared_ptr<std::vector<cca_ros::PlanningRequest>>
DemoTaskToReq::toOutput(const DemoTask &demo_task_name) {
  auto reqs = std::make_shared<std::vector<cca_ros::PlanningRequest>>();

  switch (bottle_task_name) {
  case DemoTask::GET_TO:
    break;

  case DemoTask::PICKUP_AND_CARRY_TO_DRINKSTATION:
    break;

  case DemoTask::POUR_AND_UPRIGHT:
    break;

  case DemoTask::RETURN_BOTTLE:
    break;

  case DemoTask::RETURN_ROBOT:
    break;

  default:
    throw std::invalid_argument("Unknown DemoTask value");
  }
  return reqs;
}

} // namespace cca_approach_demo
