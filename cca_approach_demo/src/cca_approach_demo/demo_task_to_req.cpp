#include "cca_approach_demo/demo_task_to_req.hpp"
#include <Eigen/src/Core/Matrix.h>
#include <affordance_util/affordance_util.hpp>
#include <string>
#include <random>

namespace cca_approach_demo {

// const Eigen::Vector3d DemoTaskToReq::AFF_TRANS_OFFSET_INCHES_ = Eigen::Vector3d(-1.25, 0.0, -6.5); // door_closing_4
// const Eigen::Vector3d DemoTaskToReq::AFF_TRANS_OFFSET_INCHES_ = Eigen::Vector3d(4.0, 0.0, -1.0); // cabinet opening
const Eigen::Vector3d DemoTaskToReq::AFF_TRANS_OFFSET_INCHES_ = Eigen::Vector3d(3.0, 0.0, -1.0); // drawer opening
const Eigen::Isometry3d DemoTaskToReq::AFF_POST_TRANSFORM_ = [](){
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = AFF_TRANS_OFFSET_INCHES_ * INCHES_TO_METERS_;
    return T;
}();
// const Eigen::Vector3d DemoTaskToReq::CAN_TRANS_OFFSET_INCHES_ = Eigen::Vector3d(-35.25, 17.0, -4.0); // door_closing_4
// const Eigen::Vector3d DemoTaskToReq::CAN_TRANS_OFFSET_INCHES_ = Eigen::Vector3d(-15.0, -2.0, 1.0); // cabinet opening
const Eigen::Vector3d DemoTaskToReq::CAN_TRANS_OFFSET_INCHES_ = Eigen::Vector3d(-4.5, 6.0, 1.0); // drawer opening
const Eigen::Matrix3d DemoTaskToReq::CAN_ROT_OFFSET_ = [](){
    Eigen::Matrix3d R;
    // R.col(0) = affordance_util::axis_to_vec(affordance_util::Axis::Z_MINUS);
    // R.col(1) = affordance_util::axis_to_vec(affordance_util::Axis::X_MINUS);
    // R.col(2) = affordance_util::axis_to_vec(affordance_util::Axis::Y);
    R.col(0) = affordance_util::axis_to_vec(affordance_util::Axis::Y_MINUS);
    R.col(1) = affordance_util::axis_to_vec(affordance_util::Axis::X_MINUS);
    R.col(2) = affordance_util::axis_to_vec(affordance_util::Axis::Z_MINUS);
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
    : cca_ros_behavior_util::EnumToReq<DemoTask>(name, config){

  // Namespaces
  using namespace affordance_util;

  // Base request
  base_req_ = std::make_shared<cca_ros::PlanningRequest>();
  base_req_->planner_config.ik_max_itr = IK_MAX_ITR_;
  base_req_->execute_trajectory = true;

  // Affordance info
  affordance_info_from_.method = PoseSpecificationMethod::FROM_FRAME_NAME;
  affordance_info_from_.frame_name = std::string(AFF_FRAME_NAME_);
  affordance_info_from_.post_transform = AFF_POST_TRANSFORM_.matrix();
  affordance_info_from_.axis_in_final_pose = axis_to_vec(affordance_util::Axis::Y_MINUS); // Cabinet and door opening
  affordance_info_from_.axis_in_final_pose = axis_to_vec(affordance_util::Axis::Z_MINUS); // Drawer opening

const Eigen::Isometry3d CAN_POST_TRANSFORM2_ = [](){
// Apply 10 degree rotation about the LOCAL z-axis
    // const double angle_deg = 25.0; // door-closing demo
    // const double angle_deg = -90.0; // cabinet-opening demo
    const double angle_deg = 45; // cabinet-opening demo
    const double angle_rad = angle_deg * M_PI / 180.0;
    // Eigen::AngleAxisd rotation(angle_rad, Eigen::Vector3d::UnitZ()); // door-closing demo
    Eigen::AngleAxisd rotation(angle_rad, Eigen::Vector3d::UnitX()); // cabinet-opening demo
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = rotation.toRotationMatrix();
    return T;
}();

auto CAN_POST_TRANSFORM_FINAL = CAN_POST_TRANSFORM_* CAN_POST_TRANSFORM2_;

  // Canonical pose info
  canonical_pose_from_.method = PoseSpecificationMethod::FROM_FRAME_NAME;
  canonical_pose_from_.frame_name = std::string(CAN_FRAME_NAME_);
  canonical_pose_from_.post_transform = CAN_POST_TRANSFORM_.matrix();
  canonical_pose_from_.post_transform = CAN_POST_TRANSFORM_FINAL.matrix();

}

std::shared_ptr<cca_ros::PlanningRequest>
DemoTaskToReq::toOutput(const DemoTask &demo_task_name) {

  // Namespaces
  using namespace cc_affordance_planner;
  using namespace affordance_util;

  auto req = std::make_shared<cca_ros::PlanningRequest>();
  *req = *base_req_;

  auto wbc_can_post_transform = CAN_POST_TRANSFORM_;
  wbc_can_post_transform.translation() += Eigen::Vector3d(0.0, 0.0, 0.2); // Move left slightly -- used only for door-closing demo


  switch (demo_task_name) {
  case DemoTask::UP:{
      // Housekeeping
      req->planning_group = "arm";
      req->task_description = TaskDescription(PlanningType::AFFORDANCE);
      req->task_description.gripper_goal_type = GripperGoalType::CONSTANT; // Keep gripper constant while closing door
      // req->task_description.vir_screw_order = affordance_util::VirtualScrewOrder::NONE;
      req->task_description.gripper_goal_type = GripperGoalType::CONSTANT; // Keep gripper constant while closing door
      req->task_description.trajectory_density = 8;
      
      // Affordance info
      req->task_description.affordance_info.type = ScrewType::TRANSLATION;
      req->task_description.affordance_info_from.method = PoseSpecificationMethod::FROM_FK;
      
      // Choose a random axis from x, y, z
      std::random_device rd;
      std::mt19937 gen(rd());
      std::uniform_int_distribution<> dis(0, 2);
      int random_axis = dis(gen);
      
      affordance_util::Axis selected_axis;
      switch(random_axis) {
          case 0: selected_axis = affordance_util::Axis::X; break;
          case 1: selected_axis = affordance_util::Axis::Y; break;
          case 2: selected_axis = affordance_util::Axis::Z; break;
      }
      
      req->task_description.affordance_info_from.axis_in_final_pose = axis_to_vec(selected_axis);
      
      // Random goal from 0 to 0.1
      std::uniform_real_distribution<> goal_dis(0.0, 0.3);
      double random_goal = goal_dis(gen);
      
      // Goals
      req->task_description.goal.affordance = random_goal;
      // req->task_description.goal.gripper = GRIPPER_OPEN_;
      req->task_description.goal.gripper = GRIPPER_CLOSE_;
      
      break;
  }

  case DemoTask::TURN:{
      // Housekeeping
      req->planning_group = "arm";
      req->task_description = TaskDescription(PlanningType::AFFORDANCE);
      req->task_description.gripper_goal_type = GripperGoalType::CONSTANT; // Keep gripper constant while closing door
      // req->task_description.vir_screw_order = affordance_util::VirtualScrewOrder::NONE;
      req->task_description.gripper_goal_type = GripperGoalType::CONSTANT; // Keep gripper constant while closing door
      req->task_description.trajectory_density = 8;
      
      // Affordance info
      req->task_description.affordance_info.type = ScrewType::ROTATION;
      req->task_description.affordance_info_from.method = PoseSpecificationMethod::FROM_FK;
      
      // Choose a random axis from x, y, z
      std::random_device rd;
      std::mt19937 gen(rd());
      std::uniform_int_distribution<> dis(0, 2);
      int random_axis = dis(gen);
      
      affordance_util::Axis selected_axis;
      switch(random_axis) {
          case 0: selected_axis = affordance_util::Axis::X; break;
          case 1: selected_axis = affordance_util::Axis::Y; break;
          case 2: selected_axis = affordance_util::Axis::Z; break;
      }
      
      req->task_description.affordance_info_from.axis_in_final_pose = axis_to_vec(selected_axis);
      
      // Random goal from 0 to π/4 radians (~45 degrees)
      std::uniform_real_distribution<> goal_dis(0.0, M_PI/2.0);
      double random_goal = goal_dis(gen);
      
      // Goals
      req->task_description.goal.affordance = random_goal;
      // req->task_description.goal.gripper = GRIPPER_OPEN_;
      req->task_description.goal.gripper = GRIPPER_CLOSE_;
      
      break;
  }

  case DemoTask::APPROACH_WITH_WHOLE_BODY:
    // Housekeeping
    req->planning_group = "mobile_body_and_arm";
    req->task_description = TaskDescription(PlanningType::APPROACH);
    req->time_step.robot_and_gripper = WHOLE_BODY_TRAJ_TIME_DELTA_;
    req->task_description.trajectory_density = WHOLE_BODY_TRAJ_DENSITY_;
    req->task_description.gripper_goal_type = GripperGoalType::CONTINUOUS;
  
    // Affordance info
    req->task_description.affordance_info.type = DOOR_AFFORDANCE_TYPE_;
    req->task_description.affordance_info_from = affordance_info_from_;

    // Canonical (affordative) pose info
    req->task_description.canonical_pose_from = canonical_pose_from_;
    req->task_description.canonical_pose_from.post_transform = wbc_can_post_transform.matrix();

    // Goals
    req->task_description.goal.affordance = FROM_DOOR_CLOSE_/2.0;
    // req->task_description.goal.gripper = GRIPPER_HALFWAY_OPEN_;
    req->task_description.goal.gripper = GRIPPER_CLOSE_;

    break;

  case DemoTask::APPROACH_WITH_ARM:
    // Housekeeping
    req->planning_group = "arm";
    req->task_description = TaskDescription(PlanningType::APPROACH);
    req->time_step.robot_and_gripper = ARM_TRAJ_TIME_DELTA_;
    req->task_description.trajectory_density = ARM_TRAJ_DENSITY_;
    // req->task_description.gripper_goal_type = GripperGoalType::CONTINUOUS;
    req->task_description.gripper_goal_type = GripperGoalType::CONSTANT; // Keep gripper constant while closing door

    // Affordance info
    req->task_description.affordance_info.type = DOOR_AFFORDANCE_TYPE_;
    req->task_description.affordance_info_from = affordance_info_from_;

    // Canonical (affordative) pose info
    req->task_description.canonical_pose_from = canonical_pose_from_;

    // Goals
    req->task_description.goal.affordance = FROM_DOOR_CLOSE_;
    // req->task_description.goal.gripper = GRIPPER_OPEN_ * 0.15; // Almost closed
    req->task_description.goal.gripper = GRIPPER_CLOSE_; // Almost closed
    
    break;

  case DemoTask::CLOSE_DOOR:
    // Housekeeping
    req->planning_group = "arm";
    req->task_description = TaskDescription(PlanningType::AFFORDANCE);
    req->task_description.gripper_goal_type = GripperGoalType::CONSTANT; // Keep gripper constant while closing door
    req->task_description.trajectory_density = ARM_TRAJ_DENSITY_;
    // req->task_description.vir_screw_order = affordance_util::VirtualScrewOrder::NONE;
    req->time_step.robot_and_gripper = ARM_TRAJ_TIME_DELTA_;

    // Affordance info
    req->task_description.affordance_info.type = DOOR_AFFORDANCE_TYPE_;
    req->task_description.affordance_info_from = affordance_info_from_;

    // Canonical (affordative) pose info -- Just for logging purposes (from planner result since for a vec of tasks it will put out the last task description)
    req->task_description.canonical_pose_from = canonical_pose_from_;

    // Goals
    req->task_description.goal.affordance = TO_DOOR_CLOSE_;
    req->task_description.goal.gripper = GRIPPER_CLOSE_;
    
    break;

  default:
    throw std::invalid_argument("Unknown DemoTask enum");
  }
  return req;
}

DemoTasksToReqs::DemoTasksToReqs(const std::string &name,
                                     const BT::NodeConfig &config)
    : cca_ros_behavior_util::EnumToReqs<DemoTasks>(name, config),
      demo_task_to_req_(std::make_shared<DemoTaskToReq>(name, config)) {}

std::shared_ptr<std::vector<cca_ros::PlanningRequest>>
DemoTasksToReqs::toOutput(const DemoTasks &demo_tasks_name) {
  auto reqs = std::make_shared<std::vector<cca_ros::PlanningRequest>>();

  switch (demo_tasks_name) {
  case DemoTasks::START_POSE:
    reqs->emplace_back(
        *demo_task_to_req_->toOutput(DemoTask::UP));
    reqs->emplace_back(*demo_task_to_req_->toOutput(
        DemoTask::TURN));
    break;
  case DemoTasks::WHOLE_BODY:
    reqs->emplace_back(
        *demo_task_to_req_->toOutput(DemoTask::APPROACH_WITH_WHOLE_BODY));
    break;

  case DemoTasks::ARM:
    // Sleep to allow user to reposition robot if needed
    // std::this_thread::sleep_for(std::chrono::seconds(1));
    reqs->emplace_back(
        *demo_task_to_req_->toOutput(DemoTask::APPROACH_WITH_ARM));
    reqs->emplace_back(*demo_task_to_req_->toOutput(
        DemoTask::CLOSE_DOOR));
    break;

  default:
    throw std::invalid_argument("Unknown DemoTasks value");
  }
  return reqs;
}

} // namespace cca_approach_demo
