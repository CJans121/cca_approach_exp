#include "cca_approach_demo/demo_task_to_req.hpp"
#include <Eigen/src/Core/Matrix.h>
#include <string>

namespace cca_approach_demo {

const Eigen::Vector3d DemoTaskToReq::AFF_TRANS_OFFSET_INCHES_ = Eigen::Vector3d(0.0, 0.0, -6.0);
const Eigen::Isometry3d DemoTaskToReq::AFF_POST_TRANSFORM_ = [](){
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = AFF_TRANS_OFFSET_INCHES_ * INCHES_TO_METERS_;
    return T;
}();
const Eigen::Vector3d DemoTaskToReq::CAN_TRANS_OFFSET_INCHES_ = Eigen::Vector3d(6.0, 23.5, -3.0);
const Eigen::Matrix3d DemoTaskToReq::CAN_ROT_OFFSET_ = [](){
    Eigen::Matrix3d R;
    R.col(0) = affordance_util::axis_to_vec(affordance_util::Axis::Z_MINUS);
    R.col(1) = affordance_util::axis_to_vec(affordance_util::Axis::X_MINUS);
    R.col(2) = affordance_util::axis_to_vec(affordance_util::Axis::Y);
    return R;
}();
const Eigen::Isometry3d DemoTaskToReq::CAN_POST_TRANSFORM_ = [](){
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = CAN_TRANS_OFFSET_INCHES_ * INCHES_TO_METERS_;
    T.linear() = CAN_ROT_OFFSET_;
    return T;
}();


DemoTaskToReq::DemoTaskToReq(const std::string &name,
                                     const BT::NodeConfig &config)
    : cca_ros_behavior::EnumToReq<DemoTask>(name, config){

  base_req_ = std::make_shared<cca_ros::PlanningRequest>();
  base_req_->planner_config.ik_max_itr = IK_MAX_ITR_;
  base_req_->execute_trajectory = true;
  base_req_->task_description.gripper_goal_type = affordance_util::GripperGoalType::CONTINUOUS;

  // Affordance info
  affordance_info_from_.method = affordance_util::PoseSpecificationMethod::FROM_FRAME_NAME;
  affordance_info_from_.frame_name = std::string(AFF_FRAME_NAME_);
  affordance_info_from_.post_transform = AFF_POST_TRANSFORM_.matrix();
  affordance_info_from_.axis_in_final_pose = affordance_util::axis_to_vec(affordance_util::Axis::Y_MINUS);

  // Canonical pose info
  canonical_pose_from_.method = affordance_util::PoseSpecificationMethod::FROM_FRAME_NAME;
  canonical_pose_from_.frame_name = std::string(CAN_FRAME_NAME_);
  canonical_pose_from_.post_transform = CAN_POST_TRANSFORM_.matrix();

}

std::shared_ptr<cca_ros::PlanningRequest>
DemoTaskToReq::toOutput(const DemoTask &demo_task_name) {
  auto req = std::make_shared<cca_ros::PlanningRequest>();
  *req = *base_req_;

  // Affordance info

  switch (demo_task_name) {
  case DemoTask::APPROACH_WITH_WHOLE_BODY:
    // Housekeeping
    req->planning_group = "mobile_body_and_arm";
    req->task_description = cc_affordance_planner::TaskDescription(cc_affordance_planner::PlanningType::APPROACH);
    req->time_step.robot_and_gripper = WHOLE_BODY_TRAJ_TIME_DELTA_;
  
    // Affordance info
    req->task_description.affordance_info.type = DOOR_AFFORDANCE_TYPE_;
    req->task_description.affordance_info_from = affordance_info_from_;

    // Canonical (affordative) pose info
    req->task_description.canonical_pose_from = canonical_pose_from_;

    // Goals
    req->task_description.goal.affordance = FROM_DOOR_CLOSE_;
    req->task_description.goal.gripper = GRIPPER_HALFWAY_OPEN_;

    break;

  case DemoTask::APPROACH_WITH_ARM:
    // Housekeeping
    req->planning_group = "arm";
    req->task_description = cc_affordance_planner::TaskDescription(cc_affordance_planner::PlanningType::APPROACH);
    req->time_step.robot_and_gripper = ARM_TRAJ_TIME_DELTA_;

    // Affordance info
    req->task_description.affordance_info.type = DOOR_AFFORDANCE_TYPE_;
    req->task_description.affordance_info_from = affordance_info_from_;

    // Canonical (affordative) pose info
    req->task_description.canonical_pose_from = canonical_pose_from_;

    // Goals
    req->task_description.goal.affordance = FROM_DOOR_CLOSE_;
    req->task_description.goal.gripper = GRIPPER_CLOSE_;
    
    break;

  case DemoTask::CLOSE_DOOR:
    // Housekeeping
    req->planning_group = "arm";
    req->task_description = cc_affordance_planner::TaskDescription(cc_affordance_planner::PlanningType::AFFORDANCE);
    req->task_description.gripper_goal_type = affordance_util::GripperGoalType::CONSTANT; // Keep gripper constant while closing door
    req->time_step.robot_and_gripper = ARM_TRAJ_TIME_DELTA_;

    // Affordance info
    req->task_description.affordance_info.type = DOOR_AFFORDANCE_TYPE_;
    req->task_description.affordance_info_from = affordance_info_from_;

    // Goals
    req->task_description.goal.affordance = TO_DOOR_CLOSE_;
    req->task_description.goal.gripper = GRIPPER_CLOSE_;
    
    break;

  default:
    throw std::invalid_argument("Unknown DemoTask enum");
  }
  return req;
}

} // namespace cca_approach_demo
