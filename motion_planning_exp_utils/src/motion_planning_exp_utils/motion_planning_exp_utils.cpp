#include "motion_planning_exp_utils/motion_planning_exp_utils.hpp"
#include <algorithm>
#include <tf2_eigen/tf2_eigen.hpp>

namespace motion_planning_exp_utils {

// Random pose generator
geometry_msgs::msg::Pose sampleRandomPose(const Box &box,
                                          const RpyBounds &rpy_bounds,
                                          const Eigen::Isometry3d &ee_transform, std::mt19937 &gen) {
  // Distributions for local offsets relative to EE_LINK
  std::uniform_real_distribution<> dist_x(box.x_min, box.x_max);
  std::uniform_real_distribution<> dist_y(box.y_min, box.y_max);
  std::uniform_real_distribution<> dist_z(box.z_min, box.z_max);
  std::uniform_real_distribution<> dist_r(rpy_bounds.r_min, rpy_bounds.r_max);
  std::uniform_real_distribution<> dist_p(rpy_bounds.p_min, rpy_bounds.p_max);
  std::uniform_real_distribution<> dist_yaw(rpy_bounds.y_min, rpy_bounds.y_max);
  
  // Create local transform in EE frame
  Eigen::Isometry3d local_transform = Eigen::Isometry3d::Identity();
  local_transform.translation() = Eigen::Vector3d(dist_x(gen), dist_y(gen), dist_z(gen));
  local_transform.rotate(
      Eigen::AngleAxisd(dist_yaw(gen), Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(dist_p(gen), Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(dist_r(gen), Eigen::Vector3d::UnitX())
  );
  
  // Transform to reference frame
  Eigen::Isometry3d global_transform = ee_transform * local_transform;
  
  // Convert to ROS message
  return tf2::toMsg(global_transform);
}

// Computes total Euclidean length of joint trajectory in joint space
double computeJointTrajectoryLength(
    const trajectory_msgs::msg::JointTrajectory &trajectory, const std::vector<std::string> &joint_names) {
  if (trajectory.points.size() < 2)
    return 0.0;

  double length = 0.0;
  for (size_t i = 1; i < trajectory.points.size(); ++i) {
    double sq_dist = 0.0;
    const auto &prev = trajectory.points[i - 1].positions;
    const auto &curr = trajectory.points[i].positions;
    for (size_t j = 0; j < curr.size(); ++j) {
      if (std::find(joint_names.begin(), joint_names.end(), trajectory.joint_names.at(j)) == joint_names.end())
        continue;
      const double delta = curr[j] - prev[j];
      sq_dist += delta * delta;
    }
    length += std::sqrt(sq_dist);
  }
  return length;
}

// Computes the time step at which the largest step relative to its joint's limit takes place at that limit
double computeUniformTimeStep(const std::vector<Eigen::VectorXd> &trajectory,
                              const Eigen::VectorXd &max_velocities, double min_time_step) {
  const Eigen::Index nof_joints = max_velocities.size();
  double time_step = min_time_step;
  for (size_t i = 1; i < trajectory.size(); ++i) {
    const double step_time = ((trajectory[i].head(nof_joints) - trajectory[i - 1].head(nof_joints)).array().abs() /
                              max_velocities.array()).maxCoeff();
    time_step = std::max(time_step, step_time);
  }
  return time_step;
}

// Computes path length in Cartesian space (position + orientation)
CartesianDistance computeCartesianPathLength(const robot_trajectory::RobotTrajectory &rt,
                                  const std::string &link_name) {
  CartesianDistance total; // Initialize to zero
  total.position = 0.0;
  total.orientation = 0.0;

  for (size_t i = 1; i < rt.getWayPointCount(); ++i) {
    const Eigen::Isometry3d prev =
        rt.getWayPoint(i - 1).getGlobalLinkTransform(link_name);
    const Eigen::Isometry3d curr =
        rt.getWayPoint(i).getGlobalLinkTransform(link_name);

    const Eigen::Vector3d dp = curr.translation() - prev.translation();
    const Eigen::AngleAxisd dR(prev.linear().inverse() * curr.linear());

    // Sum linear and angular path lengths
    total.position += dp.norm();
    total.orientation += std::abs(dR.angle());
  }
  return total;
}

// Resamples a trajectory along straight joint-space lines between waypoints
robot_trajectory::RobotTrajectory interpolateTrajectory(const robot_trajectory::RobotTrajectory &rt,
                                  double max_joint_step) {
  robot_trajectory::RobotTrajectory result(rt.getRobotModel(), rt.getGroup());
  if (rt.getWayPointCount() == 0)
    return result;

  const auto *joint_model_group = rt.getGroup();
  result.addSuffixWayPoint(rt.getFirstWayPoint(), 0.0);

  Eigen::VectorXd prev, curr;
  for (size_t i = 1; i < rt.getWayPointCount(); ++i) {
    rt.getWayPoint(i - 1).copyJointGroupPositions(joint_model_group, prev);
    rt.getWayPoint(i).copyJointGroupPositions(joint_model_group, curr);
    const double max_delta = (curr - prev).cwiseAbs().maxCoeff();
    const int steps = std::max(1, static_cast<int>(std::ceil(max_delta / max_joint_step)));
    for (int k = 1; k <= steps; ++k) {
      moveit::core::RobotState state(rt.getWayPoint(i));
      if (k < steps) {
        const Eigen::VectorXd q = prev + (curr - prev) * (static_cast<double>(k) / steps);
        state.setJointGroupPositions(joint_model_group, q);
      }
      state.update();
      result.addSuffixWayPoint(state, 0.0);
    }
  }
  return result;
}

// Checks joint limits at waypoints, and collisions at and between waypoints
bool isTrajectoryValid(const planning_scene::PlanningSceneConstPtr &scene, const robot_trajectory::RobotTrajectory &rt,
                       double max_joint_step) {
  if (rt.getWayPointCount() == 0)
    return false;

  // Enough for the whole path, since joints move linearly between waypoints
  for (size_t i = 0; i < rt.getWayPointCount(); ++i) {
    if (!rt.getWayPoint(i).satisfiesBounds(rt.getGroup()))
      return false;
  }

  const robot_trajectory::RobotTrajectory path = interpolateTrajectory(rt, max_joint_step);
  for (size_t i = 0; i < path.getWayPointCount(); ++i) {
    collision_detection::CollisionRequest request;
    collision_detection::CollisionResult result;
    moveit::core::RobotState state(path.getWayPoint(i));
    state.update();
    scene->checkCollision(request, result, state);
    if (result.collision)
      return false;
  }
  return true;
}

// Largest single-joint change between consecutive waypoints
double computeMaxJointStep(const robot_trajectory::RobotTrajectory &rt) {
  double max_step = 0.0;
  for (size_t i = 1; i < rt.getWayPointCount(); ++i) {
    for (const int index : rt.getGroup()->getVariableIndexList())
      max_step = std::max(max_step, std::abs(rt.getWayPoint(i).getVariablePosition(index) -
                                             rt.getWayPoint(i - 1).getVariablePosition(index)));
  }
  return max_step;
}

// Median distance between consecutive waypoints at a link
double computeMedianStep(const robot_trajectory::RobotTrajectory &rt, const std::string &link_name) {
  std::vector<double> steps;
  std::optional<Eigen::Vector3d> previous;
  for (size_t i = 0; i < rt.getWayPointCount(); ++i) {
    moveit::core::RobotState state(rt.getWayPoint(i));
    state.update();
    const Eigen::Vector3d position = state.getGlobalLinkTransform(link_name).translation();
    if (previous)
      steps.push_back((position - *previous).norm());
    previous = position;
  }
  if (steps.empty())
    return 0.0;
  std::sort(steps.begin(), steps.end());
  const size_t n = steps.size();
  return n % 2 ? steps[n / 2] : 0.5 * (steps[n / 2 - 1] + steps[n / 2]);
}

// Computes pose error between target and actual pose 
CartesianPoseError computePoseError(const geometry_msgs::msg::Pose &target,
                                   const geometry_msgs::msg::Pose &actual) {
  CartesianPoseError err;

  // Convert to Eigen types
  Eigen::Isometry3d T_target;
  tf2::fromMsg(target, T_target);
  Eigen::Isometry3d T_actual;
  tf2::fromMsg(actual, T_actual);

  // Compute error
  Eigen::Isometry3d T_error = T_target.inverse() * T_actual;

  // Extract position error
  err.position = T_error.translation().norm();

  // Extract orientation error
  Eigen::AngleAxisd angle_axis(T_error.rotation());
  err.orientation = std::abs(angle_axis.angle());

  return err;
}

// Get transform from RViz Visual Tools frame to robot base frame
Eigen::Isometry3d getTransform(const moveit::core::RobotStatePtr &state, const std::string& ref_frame, const std::string& target_frame) {
  const Eigen::Isometry3d T_w_ref =
      state->getGlobalLinkTransform(ref_frame);
  const Eigen::Isometry3d T_w_target = state->getGlobalLinkTransform(target_frame);
  return T_w_ref.inverse() * T_w_target;
}

// Visualize pose as axis marker in RViz
void publishPose(const rviz_visual_tools::RvizVisualToolsPtr &rviz_visual_tools,
                 const Eigen::Isometry3d &T_rvt_pose_ref,
                 const geometry_msgs::msg::Pose &pose) {
  Eigen::Isometry3d isometry3d;
  tf2::fromMsg(pose, isometry3d);
  const Eigen::Isometry3d pose_in_rvt = T_rvt_pose_ref * isometry3d;
  const geometry_msgs::msg::Pose pose_msg = tf2::toMsg(pose_in_rvt);
  rviz_visual_tools->publishAxis(pose_msg, rviz_visual_tools::Scales::LARGE);
  rviz_visual_tools->trigger();
}

// Visualize sampling box as wireframe cuboid in RViz
void publishBox(const rviz_visual_tools::RvizVisualToolsPtr &rviz_visual_tools,
                const Eigen::Isometry3d &T_rvt_box_ref, const Box &box) {
  Eigen::Isometry3d box_pose = Eigen::Isometry3d::Identity();
  box_pose.translation() = Eigen::Vector3d((box.x_min + box.x_max) / 2.0,
                                           (box.y_min + box.y_max) / 2.0,
                                           (box.z_min + box.z_max) / 2.0);

  const double box_depth = box.x_max - box.x_min;
  const double box_width = box.y_max - box.y_min;
  const double box_height = box.z_max - box.z_min;

  const Eigen::Isometry3d box_pose_in_rvt = T_rvt_box_ref * box_pose;

  rviz_visual_tools->publishWireframeCuboid(
      box_pose_in_rvt, box_depth, box_width, box_height,
      rviz_visual_tools::GREEN, "sampling_box");
  rviz_visual_tools->trigger();
}

} // namespace motion_planning_exp_utils
