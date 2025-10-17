#ifndef MOTION_PLANNING_EXP_UTILS_HPP_
#define MOTION_PLANNING_EXP_UTILS_HPP_

/**
 * @file motion_planning_exp_utils.hpp
 * @brief Declarations for motion planning experiment utilities including random
 * pose sampling, trajectory analysis, and visualization support for
 * MoveIt-based experiments.
 * @author Crasun Jans
 */

#include <Eigen/Geometry>
#include <cmath>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp> // For tf2::toMsg(tf2::Quaternion)
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace motion_planning_exp_utils {

/**
 * @brief Holds info for Move Group configuration
 */
struct MoveGroupConfig {
  std::string planning_group;
  std::string ee_link;
  std::string base_frame;

  std::string planner_id;

  double ik_timeout; // seconds
  unsigned int ik_attempts;

  double position_tolerance;    // meters
  double orientation_tolerance; // radians
  double planning_time;         // seconds
};

/**
 * @brief Represents an axis-aligned 3D bounding box for spatial sampling.
 */
struct Box {
  double x_min; /**< Minimum X coordinate. */
  double y_min; /**< Minimum Y coordinate. */
  double z_min; /**< Minimum Z coordinate. */
  double x_max; /**< Maximum X coordinate. */
  double y_max; /**< Maximum Y coordinate. */
  double z_max; /**< Maximum Z coordinate. */
};

/**
 * @brief Rotation bounds in roll-pitch-yaw (rpy) for orientation sampling.
 */
struct RpyBounds {
  double r_min; /**< Minimum roll angle. */
  double p_min; /**< Minimum pitch angle. */
  double y_min; /**< Minimum yaw angle. */
  double r_max; /**< Maximum roll angle. */
  double p_max; /**< Maximum pitch angle. */
  double y_max; /**< Maximum yaw angle. */
};

struct IKValidPoseSamplingInfo {
  moveit::planning_interface::MoveGroupInterface move_group;
  motion_planning_exp_utils::MoveGroupConfig config;
  Box &box;
  RpyBounds &rpy_bounds;
  int num_valid_poses;
  int ik_attempt_scale = 10;
};

/**
 * @brief Generates a random pose within a box and rotation bounds.
 * @param box The spatial bounding region for position sampling.
 * @param rpy_bounds The roll, pitch, and yaw limits for orientation sampling.
 * @return A randomly sampled pose within the specified bounds.
 */
geometry_msgs::msg::Pose
sampleRandomPose(const motion_planning_exp_utils::Box &box,
                 const motion_planning_exp_utils::RpyBounds &rpy_bounds);

/**
 * @brief Samples a set of robot end-effector poses that have valid inverse
 * kinematics solutions.
 * @param move_group Reference to MoveIt MoveGroupInterface for IK computation.
 * @param num_valid_poses Desired number of IK-valid poses.
 * @param box Spatial bounds for position sampling.
 * @param rpy_bounds Orientation bounds for sampling.
 * @param ik_attempt_scale Scaling factor to increase random sampling attempts.
 * @return Vector of IK-valid poses.
 */
std::vector<geometry_msgs::msg::Pose>
sampleIKValidPoses(const IKValidPoseSamplingInfo &info);

/**
 * @brief Computes the total joint-space path length of a trajectory.
 * @param trajectory The robot joint trajectory.
 * @return The cumulative Euclidean distance between subsequent joint positions.
 */
double computeJointTrajectoryLength(
    const trajectory_msgs::msg::JointTrajectory &trajectory);

/**
 * @brief Computes the maximum single-joint delta across the trajectory.
 * @param trajectory The robot joint trajectory.
 * @return The largest position difference between consecutive trajectory points
 * for any joint.
 */
double
computeMaxJointDelta(const trajectory_msgs::msg::JointTrajectory &trajectory);

/**
 * @brief Computes the Cartesian path length (translation and rotation) along a
 * trajectory.
 * @param rt The MoveIt robot trajectory.
 * @param link_name The name of the link to compute the path for.
 * @return The total path length combining position and orientation changes.
 */
double computeCartesianPathLength(const robot_trajectory::RobotTrajectory &rt,
                                  const std::string &link_name);

/**
 * @brief Computes the final six-dimensional (xyz + rpy) pose error.
 * @param target The target pose.
 * @param actual The actual achieved pose.
 * @return Tuple containing translation and rotation errors (dx, dy, dz, dr, dp,
 * dyaw).
 */
std::tuple<double, double, double, double, double, double>
computeFinalPoseError(const geometry_msgs::msg::Pose &target,
                      const geometry_msgs::msg::Pose &actual);

/**
 * @brief Computes the homogeneous transformation from the RViz Visual Tools
 * frame to the robot base.
 * @param state The current robot state.
 * @return The transformation matrix from RViz Visual Tools to base coordinate
 * frame.
 */
Eigen::Isometry3d getRvtToBaseHtm(moveit::core::RobotStatePtr &state);

/**
 * @brief Publishes a single pose to RViz as an axis marker.
 * @param rviz_visual_tools Pointer to the RvizVisualTools instance.
 * @param T_rvt_base Transform from RViz Visual Tools to the robot base.
 * @param pose The pose to be visualized.
 */
void publishPose(const rviz_visual_tools::RvizVisualToolsPtr &rviz_visual_tools,
                 const Eigen::Isometry3d &T_rvt_base,
                 const geometry_msgs::msg::Pose &pose);

/**
 * @brief Publishes a wireframe box showing the sampling region in RViz.
 * @param rviz_visual_tools Pointer to the RvizVisualTools instance.
 * @param T_rvt_base Transform from RViz Visual Tools to the robot base.
 * @param box The spatial bounds of the box.
 */
void publishBox(const rviz_visual_tools::RvizVisualToolsPtr &rviz_visual_tools,
                const Eigen::Isometry3d &T_rvt_base,
                const motion_planning_exp_utils::Box &box);

} // namespace motion_planning_exp_utils

#endif // MOTION_PLANNING_EXP_UTILS_HPP_
