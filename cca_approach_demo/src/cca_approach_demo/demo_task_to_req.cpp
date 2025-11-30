#include "cca_approach_demo/demo_task_to_req.hpp"

namespace cca_approach_demo {

DemoTaskToReq::DemoTaskToReq(const std::string &name,
                                     const BT::NodeConfig &config)
    : cca_ros_behavior::EnumToReq<DemoTask>(name, config){}

std::shared_ptr<cca_ros::PlanningRequest>
DemoTaskToReq::toOutput(const DemoTask &demo_task_name) {
  auto req = std::make_shared<cca_ros::PlanningRequest>();

  switch (demo_task_name) {
  case DemoTask::APPROACH_WITH_WHOLE_BODY:
    break;

  case DemoTask::APPROACH_WITH_ARM:
    break;

  case DemoTask::CLOSE_DOOR:
    break;

  default:
    throw std::invalid_argument("Unknown DemoTask enum");
  }
  return req;
}

} // namespace cca_approach_demo
