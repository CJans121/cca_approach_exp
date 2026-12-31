#ifndef MOTION_PLANNING_EXP_UTILS_HPP_
#define MOTION_PLANNING_EXP_UTILS_HPP_

/**
 * @file motion_planning_exp_utils.hpp
 * @brief Utility declarations for motion planning experiments.
 *
 * This module provides helper structures and functions for sampling random
 * end-effector poses, validating inverse kinematics (IK) solutions, analyzing
 * trajectory properties, and visualizing experiment results in RViz. These
 * utilities are designed to simplify experimental setups and performance
 * evaluation for robotic motion planning using MoveIt and/or other planners.
 *
 * Major functionalities include:
 *  - Random pose generation within spatial and rotational bounds
 *  - Sampling of IK-valid poses
 *  - Trajectory length and delta computations in joint and Cartesian spaces
 *  - Final pose error measurement
 *  - RViz visualization support for poses and spatial regions
 *
 * @author
 *   Crasun Jans
 */

#include <Eigen/Geometry>
#include <cmath>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace motion_planning_exp_utils {

/**
* @brief Designed to hold position and orientation distance between two cartesian poses.
*/
struct CartesianDistance{
  double position; /**< Translational distance */
  double orientation; /**< Orientational distance */
};

/**
* @brief Designed to hold position and orientation errors between two cartesian poses.
*/
struct CartesianPoseError{
  double position; /**< Error in position */
  double orientation; /**< Error in orientation */
};

/**
 * @brief Configuration data for Move Group setup.
 *
 * Contains basic parameters and tolerances required to initialize and configure
 * a MoveIt MoveGroupInterface for motion planning experiments.
 */
struct MoveGroupConfig {
  std::string planning_group; /**< Name of the MoveIt planning group. */
  std::string ee_link;        /**< End-effector link name. */
  std::string base_frame;     /**< Root frame for planning. */
  std::string planner_id;     /**< Identifier for the planner plugin. */

  double ik_timeout;        /**< Timeout for inverse kinematics (seconds). */
  unsigned int ik_attempts; /**< Number of IK attempts per target. */

  double position_tolerance;    /**< Position tolerance for motion (meters). */
  double orientation_tolerance; /**< Orientation tolerance (radians). */
  double planning_time;         /**< Maximum allowed planning time (seconds). */
};

/**
 * @brief Defines an axis-aligned 3D bounding box.
 */
struct Box {
  double x_min, y_min, z_min; /**< Minimum coordinates. */
  double x_max, y_max, z_max; /**< Maximum coordinates. */
};

/**
 * @brief Defines rotation bounds in roll-pitch-yaw for random orientation
 * sampling.
 */
struct RpyBounds {
  double r_min, p_min, y_min; /**< Minimum roll, pitch, yaw angles. */
  double r_max, p_max, y_max; /**< Maximum roll, pitch, yaw angles. */
};

/**
 * @brief Container for sampling IK-valid poses.
 *
 * Combines MoveIt interfaces and sampling parameters for multiple random
 * IK-valid pose generation.
 */
struct IKValidPoseSamplingInfo {
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface>
      move_group_ptr; /**< MoveGroup interface reference. */
  motion_planning_exp_utils::MoveGroupConfig
      config;            /**< Move group configuration parameters. */
  motion_planning_exp_utils::Box box;              /**< Spatial bounds for position sampling. */
  motion_planning_exp_utils::RpyBounds rpy_bounds; /**< Bounds for orientation sampling. */
  int num_valid_poses;   /**< Target number of valid poses. */
  int ik_attempt_scale =
      10; /**< Scale factor for maximum IK sampling attempts. */
};

/**
 * @brief Uniformly samples a random pose within given spatial and orientation
 * bounds defined in the EE frame.
 *
 * @param box Spatial bounding region for position sampling.
 * @param rpy_bounds Roll, pitch, and yaw angle limits.
 * @param ee_transform Transform from the reference frame to the EE frame.
 * @return Randomly sampled pose in geometry_msgs format.
 */
geometry_msgs::msg::Pose
sampleRandomPose(const motion_planning_exp_utils::Box &box,
                 const motion_planning_exp_utils::RpyBounds &rpy_bounds,
                 const Eigen::Isometry3d &ee_transform);

/**
 * @brief Samples a given number of IK-valid end-effector poses.
 *
 * Performs multiple random pose samples within the specified box and rotation
 * bounds, checking for valid IK solutions using the provided MoveIt
 * MoveGroupInterface.
 *
 * @param info Structure containing MoveGroup interface, configuration, and
 * bounds.
 * @return Vector of poses with valid inverse kinematics solutions.
 */
std::vector<geometry_msgs::msg::Pose>
sampleIKValidPoses(const IKValidPoseSamplingInfo &info);

/**
 * @brief Computes total joint-space path length of a trajectory.
 *
 * @param trajectory Joint trajectory.
 * @return Sum of Euclidean distances between subsequent joint position vectors.
 */
double computeJointTrajectoryLength(
    const trajectory_msgs::msg::JointTrajectory &trajectory);

/**
 * @brief Computes maximum joint displacement between consecutive points.
 *
 * @param trajectory Joint trajectory.
 * @return Largest difference in position between adjacent waypoints for any
 * joint.
 */
double
computeMaxJointDelta(const trajectory_msgs::msg::JointTrajectory &trajectory);

/**
 * @brief Computes Cartesian path length for a specified link.
 *
 * Includes both translational and rotational motion between trajectory
 * waypoints.
 *
 * @param rt Robot trajectory.
 * @param link_name Link name whose motion is measured.
 * @return CartesianDistance object indicating total path length in Cartesian space in terms of position and orientation.
 */
CartesianDistance computeCartesianPathLength(const robot_trajectory::RobotTrajectory &rt,
                                  const std::string &link_name);

/**
 * @brief Resamples a trajectory along straight joint-space lines between its waypoints. The original waypoints are kept.
 *
 * Joint values are interpolated as they are, i.e. continuous joints are not wrapped.
 *
 * @param rt Robot trajectory.
 * @param max_joint_step Largest allowed motion of any joint between consecutive points of the result (radians).
 * @return Resampled trajectory. Its waypoint durations are zero.
 */
robot_trajectory::RobotTrajectory interpolateTrajectory(const robot_trajectory::RobotTrajectory &rt,
                                  double max_joint_step);

/**
 * @brief Checks a trajectory for joint-limit violations at its waypoints and for collisions at and between its
 * waypoints.
 *
 * @param scene Planning scene to check against.
 * @param rt Robot trajectory.
 * @param max_joint_step Resolution of the collision check, see interpolateTrajectory (radians).
 * @return True if the trajectory has waypoints and no violations.
 */
bool isTrajectoryValid(const planning_scene::PlanningSceneConstPtr &scene, const robot_trajectory::RobotTrajectory &rt,
                       double max_joint_step);

/**
 * @brief Computes the pose error between a target and actual pose.
 *
 * @param target Target pose (goal).
 * @param actual Actual achieved pose.
 * @return CartesianPoseError representing translational and rotational errors.
 */
CartesianPoseError computePoseError(const geometry_msgs::msg::Pose &target,
                      const geometry_msgs::msg::Pose &actual);

/**
 * @brief Given a robot state pointer, computes the homogeneous transformation from a reference to target frame.
 *
 * @param state Current robot state pointer.
 * @param ref_frame Name of the reference frame
 * @param target_frame Name of the target frame
 * @return Transformation matrix from the reference frame to target frame
 * base.
 */
Eigen::Isometry3d getTransform(const moveit::core::RobotStatePtr &state, const std::string& ref_frame, const std::string& target_frame);

/**
 * @brief Publishes a pose as an axis marker in RViz.
 *
 * @param rviz_visual_tools Pointer to RVizVisualTools instance.
 * @param T_rvt_pose_ref Transform from RViz Visual Tools frame to the pose reference frame.
 * @param pose Pose to visualize.
 */
void publishPose(const rviz_visual_tools::RvizVisualToolsPtr &rviz_visual_tools,
                 const Eigen::Isometry3d &T_rvt_pose_ref,
                 const geometry_msgs::msg::Pose &pose);

/**
 * @brief Publishes a wireframe box marker representing the sampling region in
 * RViz.
 *
 * @param rviz_visual_tools Pointer to RVizVisualTools instance.
 * @param T_rvt_box_ref Transform from RViz Visual Tools frame to box reference frame.
 * @param box Spatial bounds of the sampled region.
 */
void publishBox(const rviz_visual_tools::RvizVisualToolsPtr &rviz_visual_tools,
                const Eigen::Isometry3d &T_rvt_box_ref,
                const motion_planning_exp_utils::Box &box);

} // namespace motion_planning_exp_utils

#endif // MOTION_PLANNING_EXP_UTILS_HPP_
