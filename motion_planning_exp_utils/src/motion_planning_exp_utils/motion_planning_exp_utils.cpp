#include "motion_planning_exp_utils/motion_planning_exp_utils.hpp"

namespace motion_planning_exp_utils {

// Random pose generator
geometry_msgs::msg::Pose sampleRandomPose(const Box &box,
                                          const RpyBounds &rpy_bounds) {
  // Use thread-local generator for thread safety and performance
  static thread_local std::mt19937 gen(std::random_device{}());
  // Distributions recreated on each call to respect current bounds
  std::uniform_real_distribution<> dist_x(box.x_min, box.x_max);
  std::uniform_real_distribution<> dist_y(box.y_min, box.y_max);
  std::uniform_real_distribution<> dist_z(box.z_min, box.z_max);
  std::uniform_real_distribution<> dist_r(rpy_bounds.r_min, rpy_bounds.r_max);
  std::uniform_real_distribution<> dist_p(rpy_bounds.p_min, rpy_bounds.p_max);
  std::uniform_real_distribution<> dist_yaw(rpy_bounds.y_min, rpy_bounds.y_max);

  geometry_msgs::msg::Pose pose;
  pose.position.x = dist_x(gen);
  pose.position.y = dist_y(gen);
  pose.position.z = dist_z(gen);

  tf2::Quaternion q;
  q.setRPY(dist_r(gen), dist_p(gen), dist_yaw(gen));
  pose.orientation = tf2::toMsg(q);

  return pose;
}

// Sample IK-valid poses, ensuring they can be reached by the robot
std::vector<geometry_msgs::msg::Pose>
sampleIKValidPoses(const IKValidPoseSamplingInfo &info) {
  std::vector<geometry_msgs::msg::Pose> valid_poses;
  const int max_attempts = info.num_valid_poses * info.ik_attempt_scale;
  int attempts = 0;

  const auto robot_model = info.move_group.getRobotModel();
  const auto *joint_model_group =
      robot_model->getJointModelGroup(info.config.planning_group);

  if (!joint_model_group) {
    RCLCPP_WARN(rclcpp::get_logger("motion_planning_exp_utils"),
                "Joint model group '%s' not found",
                info.config.planning_group.c_str());
    return valid_poses;
  }

  while (static_cast<int>(valid_poses.size()) < info.num_valid_poses &&
         attempts < max_attempts) {
    const auto pose = sampleRandomPose(info.box, info.rpy_bounds);
    auto kinematic_state = info.move_group.getCurrentState();

    // Check IK solution for pose
    const bool found_ik = kinematic_state->setFromIK(
        joint_model_group, pose, info.config.ee_link,
        info.config.ik_timeout);

    if (found_ik) {
      valid_poses.push_back(pose);
    }
    ++attempts;
  }
  return valid_poses;
}

// Computes total Euclidean length of joint trajectory in joint space
double computeJointTrajectoryLength(
    const trajectory_msgs::msg::JointTrajectory &trajectory) {
  if (trajectory.points.size() < 2)
    return 0.0;

  double length = 0.0;
  for (size_t i = 1; i < trajectory.points.size(); ++i) {
    double sq_dist = 0.0;
    const auto &prev = trajectory.points[i - 1].positions;
    const auto &curr = trajectory.points[i].positions;
    for (size_t j = 0; j < curr.size(); ++j) {
      const double delta = curr[j] - prev[j];
      sq_dist += delta * delta;
    }
    length += std::sqrt(sq_dist);
  }
  return length;
}

// Computes maximum single-joint delta between trajectory points
double
computeMaxJointDelta(const trajectory_msgs::msg::JointTrajectory &trajectory) {
  double max_delta = 0.0;
  for (size_t i = 1; i < trajectory.points.size(); ++i) {
    const auto &prev = trajectory.points[i - 1].positions;
    const auto &curr = trajectory.points[i].positions;
    for (size_t j = 0; j < curr.size(); ++j) {
      const double delta = std::abs(curr[j] - prev[j]);
      if (delta > max_delta)
        max_delta = delta;
    }
  }
  return max_delta;
}

// Computes path length in Cartesian space (position + orientation)
double computeCartesianPathLength(const robot_trajectory::RobotTrajectory &rt,
                                  const std::string &link_name) {
  double total = 0.0;
  for (size_t i = 1; i < rt.getWayPointCount(); ++i) {
    const Eigen::Isometry3d prev =
        rt.getWayPoint(i - 1).getGlobalLinkTransform(link_name);
    const Eigen::Isometry3d curr =
        rt.getWayPoint(i).getGlobalLinkTransform(link_name);

    const Eigen::Vector3d dp = curr.translation() - prev.translation();
    const Eigen::AngleAxisd dR(prev.linear().inverse() * curr.linear());

    // Sum linear and angular path lengths
    total += dp.norm() + std::abs(dR.angle());
  }
  return total;
}

// Computes final pose error between target and actual pose (translation + rpy)
std::tuple<double, double, double, double, double, double>
computeFinalPoseError(const geometry_msgs::msg::Pose &target,
                      const geometry_msgs::msg::Pose &actual) {
  const Eigen::Isometry3d T_target =
      tf2::transformToEigen(tf2::toMsg(tf2::Transform(
          tf2::Quaternion(target.orientation.x, target.orientation.y,
                          target.orientation.z, target.orientation.w),
          tf2::Vector3(target.position.x, target.position.y,
                       target.position.z))));

  const Eigen::Isometry3d T_actual =
      tf2::transformToEigen(tf2::toMsg(tf2::Transform(
          tf2::Quaternion(actual.orientation.x, actual.orientation.y,
                          actual.orientation.z, actual.orientation.w),
          tf2::Vector3(actual.position.x, actual.position.y,
                       actual.position.z))));

  const Eigen::Isometry3d T_error = T_target.inverse() * T_actual;
  const Eigen::Vector3d dp = T_error.translation();
  const Eigen::Vector3d rpy = T_error.rotation().eulerAngles(0, 1, 2);

  return {dp.x(), dp.y(), dp.z(), rpy.x(), rpy.y(), rpy.z()};
}

// Get transform from RViz Visual Tools frame to robot base frame
Eigen::Isometry3d getRvtToBaseHtm(const moveit::core::RobotStatePtr &state, const std::string& rviz_visual_tools_frame, const std::string& base_frame) {
  const Eigen::Isometry3d T_w_rvt =
      state->getGlobalLinkTransform(rviz_visual_tools_frame);
  const Eigen::Isometry3d T_w_base = state->getGlobalLinkTransform(base_frame);
  return T_w_rvt.inverse() * T_w_base;
}

// Visualize pose as axis marker in RViz
void publishPose(const rviz_visual_tools::RvizVisualToolsPtr &rviz_visual_tools,
                 const Eigen::Isometry3d &T_rvt_base,
                 const geometry_msgs::msg::Pose &pose) {
  Eigen::Isometry3d isometry3d;
  tf2::fromMsg(pose, isometry3d);
  const Eigen::Isometry3d pose_in_rvt = T_rvt_base * isometry3d;
  const geometry_msgs::msg::Pose pose_msg = tf2::toMsg(pose_in_rvt);
  rviz_visual_tools->publishAxis(pose_msg, rviz_visual_tools::Scales::MEDIUM);
  rviz_visual_tools->trigger();
}

// Visualize sampling box as wireframe cuboid in RViz
void publishBox(const rviz_visual_tools::RvizVisualToolsPtr &rviz_visual_tools,
                const Eigen::Isometry3d &T_rvt_base, const Box &box) {
  Eigen::Isometry3d box_pose = Eigen::Isometry3d::Identity();
  box_pose.translation() = Eigen::Vector3d((box.x_min + box.x_max) / 2.0,
                                           (box.y_min + box.y_max) / 2.0,
                                           (box.z_min + box.z_max) / 2.0);

  const double box_depth = box.x_max - box.x_min;
  const double box_width = box.y_max - box.y_min;
  const double box_height = box.z_max - box.z_min;

  const Eigen::Isometry3d box_pose_in_rvt = T_rvt_base * box_pose;

  rviz_visual_tools->publishWireframeCuboid(
      box_pose_in_rvt, box_depth, box_width, box_height,
      rviz_visual_tools::GREEN, "sampling_box");
  rviz_visual_tools->trigger();
}

} // namespace motion_planning_exp_utils
