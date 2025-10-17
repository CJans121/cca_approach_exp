#include <Eigen/Geometry>
#include <cmath>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace motion_planning_exp_utils {
struct Box {
  double x_min;
  double y_min;
  double z_min;
  double x_max;
  double y_max;
  double z_max;
};

struct RpyBounds {
  double r_min;
  double p_min;
  double y_min;
  double r_max;
  double p_max;
  double y_max;
};

// Random pose generator
geometry_msgs::msg::Pose
sampleRandomPose(const &motion_planning_exp_utils::Box &box,
                 const motion_planning_exp_utils::RpyBounds &rpy_bounds) {
  static std::random_device rd;
  static std::mt19937 gen(rd());
  static std::uniform_real_distribution<> x(box.x_min, box.x_max);
  static std::uniform_real_distribution<> y(box.y_min, box.y_max);
  static std::uniform_real_distribution<> z(box.z_min, box.z_max);
  static std::uniform_real_distribution<> r(rpy_bounds.r_min, rpy_bounds.r_max);
  static std::uniform_real_distribution<> p(rpy_bounds.p_min, rpy_bounds.p_max);
  static std::uniform_real_distribution<> y(rpy_bounds.y_min, rpy_bounds.y_max);

  geometry_msgs::msg::Pose pose;
  pose.position.x = x(gen);
  pose.position.y = y(gen);
  pose.position.z = z(gen);

  tf2::Quaternion q;
  q.setRPY(r(gen), p(gen), y(gen));
  pose.orientation = tf2::toMsg(q);
  return pose;
}

// Filter for IK-valid poses -- Assumes poses are in the Move Group reference
// frame
std::vector<geometry_msgs::msg::Pose>
sampleIKValidPoses(moveit::planning_interface::MoveGroupInterface &move_group,
                   int num_valid_poses,
                   const &motion_planning_exp_utils::Box &box,
                   const motion_planning_exp_utils::RpyBounds &rpy_bounds,
                   int ik_attempt_scale = 10) {
  std::vector<geometry_msgs::msg::Pose> valid_poses;
  int attempts = 0;

  // Get the robot model and joint group
  moveit::core::RobotModelConstPtr robot_model = move_group.getRobotModel();
  const moveit::core::JointModelGroup *joint_model_group =
      robot_model->getJointModelGroup(PLANNING_GROUP);

  // Try repeatedly to find IK-valid poses
  while (valid_poses.size() < static_cast<size_t>(num_valid_poses) &&
         attempts < num_valid_poses * ik_attempt_scale) {
    geometry_msgs::msg::Pose pose = sampleRandomPose(box, rpy_bounds);

    moveit::core::RobotStatePtr kinematic_state = move_group.getCurrentState();

    // Use the correct overload: (group, pose, tip_link, timeout)
    bool found_ik = kinematic_state->setFromIK(joint_model_group, pose,
                                               EE_LINK,   // end effector link
                                               IK_TIMEOUT // timeout
    );

    if (found_ik) {
      valid_poses.push_back(pose);
    }

    ++attempts;
  }

  return valid_poses;
}

// Joint-space path length
double computeJointTrajectoryLength(
    const trajectory_msgs::msg::JointTrajectory &trajectory) {
  if (trajectory.points.size() < 2)
    return 0.0;
  double length = 0.0;
  for (size_t i = 1; i < trajectory.points.size(); ++i) {
    double dist = 0.0;
    for (size_t j = 0; j < trajectory.points[i].positions.size(); ++j) {
      double delta = trajectory.points[i].positions[j] -
                     trajectory.points[i - 1].positions[j];
      dist += delta * delta;
    }
    length += std::sqrt(dist);
  }
  return length;
}

// Largest single-joint delta
double
computeMaxJointDelta(const trajectory_msgs::msg::JointTrajectory &trajectory) {
  double max_delta = 0.0;
  for (size_t i = 1; i < trajectory.points.size(); ++i) {
    for (size_t j = 0; j < trajectory.points[i].positions.size(); ++j) {
      double delta = std::abs(trajectory.points[i].positions[j] -
                              trajectory.points[i - 1].positions[j]);
      max_delta = std::max(max_delta, delta);
    }
  }
  return max_delta;
}

// Cartesian (position + orientation) path length
double computeCartesianPathLength(const robot_trajectory::RobotTrajectory &rt,
                                  const std::string &link_name) {
  double total = 0.0;
  for (size_t i = 1; i < rt.getWayPointCount(); ++i) {
    Eigen::Isometry3d prev =
        rt.getWayPoint(i - 1).getGlobalLinkTransform(link_name);
    Eigen::Isometry3d curr =
        rt.getWayPoint(i).getGlobalLinkTransform(link_name);
    Eigen::Vector3d dp = curr.translation() - prev.translation();
    Eigen::AngleAxisd dR(prev.linear().inverse() * curr.linear());
    total += dp.norm() + std::abs(dR.angle());
  }
  return total;
}

// Final pose error between requested and actual (xyz + rpy)
std::tuple<double, double, double, double, double, double>
computeFinalPoseError(const geometry_msgs::msg::Pose &target,
                      const geometry_msgs::msg::Pose &actual) {
  Eigen::Isometry3d T_target = tf2::transformToEigen(tf2::toMsg(tf2::Transform(
      tf2::Quaternion(target.orientation.x, target.orientation.y,
                      target.orientation.z, target.orientation.w),
      tf2::Vector3(target.position.x, target.position.y, target.position.z))));

  Eigen::Isometry3d T_actual = tf2::transformToEigen(tf2::toMsg(tf2::Transform(
      tf2::Quaternion(actual.orientation.x, actual.orientation.y,
                      actual.orientation.z, actual.orientation.w),
      tf2::Vector3(actual.position.x, actual.position.y, actual.position.z))));

  Eigen::Isometry3d T_error = T_target.inverse() * T_actual;
  Eigen::Vector3d dp = T_error.translation();
  Eigen::Vector3d rpy = T_error.rotation().eulerAngles(0, 1, 2);

  return {dp.x(), dp.y(), dp.z(), rpy.x(), rpy.y(), rpy.z()};
}

Eigen::Isometry3d getRvtToBaseHtm(moveit::core::RobotStatePtr &state) {

  const Eigen::Isometry3d T_w_rvt =
      state->getGlobalLinkTransform(RVIZ_VISUAL_TOOLS_FRAME);
  const Eigen::Isometry3d T_w_base = state->getGlobalLinkTransform(BASE_FRAME);
  const Eigen::Isometry3d T_rvt_base = T_w_rvt.inverse() * T_w_base;

  return T_rvt_base;
}

void publishPose(const rviz_visual_tools::RvizVisualToolsPtr &rviz_visual_tools,
                 const Eigen::Isometry3d &T_rvt_base,
                 const geometry_msgs::msg::Pose &pose) {

  Eigen::Isometry3d isometry3d;
  tf2::fromMsg(pose, isometry3d); // Convert to Isometry3d
  Eigen::Isometry3d pose_in_rvt = T_rvt_base * isometry3d;
  geometry_msgs::msg::Pose pose_in_rvt_msg = tf2::toMsg(pose_in_rvt);
  rviz_visual_tools->publishAxis(pose_in_rvt_msg,
                                 rviz_visual_tools::Scales::MEDIUM);
  rviz_visual_tools->trigger();
}

void publishSamplingBox(
    const rviz_visual_tools::RvizVisualToolsPtr &rviz_visual_tools,
    const Eigen::Isometry3d &T_rvt_base,
    const &motion_planning_exp_utils::Box &box) {

  // Compute the box pose
  Eigen::Isometry3d box_pose = Eigen::Isometry3d::Identity();
  box_pose.translation() = Eigen::Vector3d((box.x_min + box.x_max) / 2.0,
                                           (box.y_min + box.y_max) / 2.0,
                                           (box.z_min + box.z_max) / 2.0);

  // Compute dimensions (extent)
  double box_depth = BOX_X_MAX - BOX_X_MIN;
  double box_width = BOX_Y_MAX - BOX_Y_MIN;
  double box_height = BOX_Z_MAX - BOX_Z_MIN;

  // Convert the box pose to RVT frame
  const Eigen::Isometry3d box_pose_in_rvt = T_rvt_base * box_pose;

  // Publish the box
  rviz_visual_tools->publishWireframeCuboid(
      box_pose_in_rvt, box_depth, box_width, box_height,
      rviz_visual_tools::GREEN, "sampling_box");

  rviz_visual_tools->trigger();
}
} // namespace motion_planning_exp_utils
