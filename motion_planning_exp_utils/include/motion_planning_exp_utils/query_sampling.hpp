#ifndef MOTION_PLANNING_EXP_UTILS_QUERY_SAMPLING_HPP_
#define MOTION_PLANNING_EXP_UTILS_QUERY_SAMPLING_HPP_

/**
 * @file query_sampling.hpp
 * @brief Seeded sampling of start configurations and pose goals, and the query file that stores them so that every
 * method and every rerun gets the same queries. No planner is involved in the selection.
 */

#include "motion_planning_exp_utils/motion_planning_exp_utils.hpp"
#include <map>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace motion_planning_exp_utils {

/**
 * @brief Criteria that start configurations, and one IK solution of each goal, have to meet.
 */
struct StartCriteria {
  double joint_margin = 0.15;   /**< Smallest distance to a joint limit as a fraction of the joint's range. Continuous
                                   joints have no limits. */
  double self_clearance = 0.03; /**< Smallest distance (meters) between links where at least one is moved by the group,
                                   e.g. arm-arm, arm-body and arm-leg, without the pairs disabled in the SRDF. */
  std::vector<std::pair<std::string, std::string>>
      self_clearance_ignored_pairs; /**< Neighboring links that are closer than that in every configuration. They are
                                       still checked for collisions. */
  double translational_manipulability = 0.0; /**< Smallest allowed value, see computeManipulability. */
  double rotational_manipulability = 0.0;    /**< Smallest allowed value, see computeManipulability. */
};

/**
 * @brief Yoshikawa manipulability sqrt(det(J J^T)), separately for the two parts of the Jacobian, since they have
 * different units.
 */
struct Manipulability {
  double translational = 0.0; /**< From the position rows, for the origin of the link. */
  double rotational = 0.0;    /**< From the orientation rows. */
};

/**
 * @brief Measured values of a configuration and which criteria it meets.
 */
struct StartCheck {
  double joint_margin = 0.0;
  double self_clearance = 0.0;
  Manipulability manipulability;
  bool collision_free = false;
  bool joint_margin_ok = false;
  bool self_clearance_ok = false;
  bool translational_manipulability_ok = false;
  bool rotational_manipulability_ok = false;
  bool passes() const {
    return collision_free && joint_margin_ok && self_clearance_ok && translational_manipulability_ok &&
           rotational_manipulability_ok;
  }
};

/**
 * @brief How many samples each criterion rejects. A sample can be rejected by several.
 *
 * For goals, a criterion is counted when all IK solutions found for the goal fail it.
 */
struct RejectionCounts {
  int samples = 0;
  int no_ik = 0; /**< Goals only: no IK solution found. */
  int collision = 0;
  int joint_margin = 0;
  int self_clearance = 0;
  int translational_manipulability = 0;
  int rotational_manipulability = 0;
  int passed = 0;
};

/**
 * @brief A pose goal, in the base frame, and the IK solution that meets the criteria.
 */
struct GoalQuery {
  geometry_msgs::msg::Pose pose;
  std::vector<double> ik_solution;
};

/**
 * @brief A start configuration of the planning group and its goals.
 */
struct StartQuery {
  std::string name;
  std::vector<double> joints;
  StartCheck check;
  RejectionCounts goal_counts;
  std::vector<GoalQuery> goals;
};

/**
 * @brief Everything stored in a query file.
 */
struct QuerySet {
  std::string robot;
  std::string planning_group;
  std::string base_frame;
  std::string ee_link;
  unsigned int seed = 0;
  StartCriteria criteria;
  std::vector<std::string> joint_names;          /**< Order of the group's joint values. */
  std::map<std::string, double> reference_state; /**< All variables of the robot, e.g. legs and gripper. */
  RejectionCounts start_counts;
  std::vector<StartQuery> starts;
};

/**
 * @brief Parameters for sampleQueries.
 */
struct QuerySamplingInfo {
  std::string robot;
  std::string planning_group;
  std::string base_frame;
  std::string ee_link;
  unsigned int seed;
  StartCriteria criteria;           /**< The manipulability thresholds are computed and overwritten. */
  double manipulability_percentile; /**< Of the collision-free random configurations, sets both thresholds. */
  int num_random_configs;           /**< Number of collision-free random configurations to draw. */
  /** Named configurations to use as starts if they meet the criteria. */
  std::vector<std::pair<std::string, std::vector<double>>> nominal_starts;
  int num_starts; /**< Nominal plus random ones. */
  int num_goals;  /**< Per start. */
  Box box;
  RpyBounds rpy_bounds;
  int ik_attempts;           /**< IK seeds tried per goal before rejecting it. */
  int max_samples_per_goal;  /**< Gives up with an exception after this many samples per requested goal. */
};

/**
 * @brief Smallest distance of any joint of the group to one of its limits, as a fraction of the joint's range (0.5 is
 * the middle). Negative outside the limits.
 */
double computeJointMargin(const moveit::core::RobotState &state, const moveit::core::JointModelGroup *group);

/**
 * @brief Smallest distance between two links where at least one is moved by the group. Pairs in the allowed collision
 * matrix and the given ones are skipped.
 */
double computeSelfClearance(const planning_scene::PlanningScene &scene, const moveit::core::RobotState &state,
                            const std::string &group,
                            const std::vector<std::pair<std::string, std::string>> &ignored_pairs = {});

/**
 * @brief Translational and rotational manipulability of the group at a link. Neither depends on the reference frame.
 */
Manipulability computeManipulability(const moveit::core::RobotState &state, const moveit::core::JointModelGroup *group,
                             const std::string &link_name);

/**
 * @brief Measures a configuration and compares it with the criteria.
 */
StartCheck checkStart(const planning_scene::PlanningScene &scene, const moveit::core::RobotState &state,
                      const std::string &group, const std::string &link_name, const StartCriteria &criteria);

/**
 * @brief Samples starts and goals. Gives the same result for the same seed.
 *
 * @param reference_state State that provides the joints outside of the group.
 */
QuerySet sampleQueries(const planning_scene::PlanningScene &scene, const moveit::core::RobotState &reference_state,
                       const QuerySamplingInfo &info);

/**
 * @brief Writes a query file (YAML) with full floating-point precision.
 */
void writeQueries(const QuerySet &queries, const std::string &path);

/**
 * @brief Reads the parts of a query file that are needed to run it, i.e. all but the sampling statistics.
 */
QuerySet readQueries(const std::string &path);

/**
 * @brief Full robot state of a start query.
 */
moveit::core::RobotState getStartState(const moveit::core::RobotModelConstPtr &model, const QuerySet &queries,
                                       const StartQuery &start);

} // namespace motion_planning_exp_utils

#endif // MOTION_PLANNING_EXP_UTILS_QUERY_SAMPLING_HPP_
