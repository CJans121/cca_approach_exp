#ifndef MOTION_PLANNING_EXP_UTILS_QUERY_SAMPLING_HPP_
#define MOTION_PLANNING_EXP_UTILS_QUERY_SAMPLING_HPP_

/**
 * @file query_sampling.hpp
 * @brief Seeded sampling of start configurations, pose goals and affordative tasks, and the query file that stores them
 * so that every method and every rerun gets the same queries. No planner is involved in selecting starts and goals. Tasks
 * are kept if any of the given post-grasp solvers can do them.
 */

#include "motion_planning_exp_utils/motion_planning_exp_utils.hpp"
#include <functional>
#include <map>
#include <optional>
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
 * @brief Motion of a grasped object along a screw axis, in the base frame.
 */
struct Affordance {
  std::string type;         /**< "rotation", "translation" or "screw". */
  Eigen::Vector3d axis;     /**< Unit vector. */
  Eigen::Vector3d location; /**< A point on the axis. */
  double pitch = 0.0;       /**< Meters per radian, only for screws. */
  double displacement = 0.0; /**< Task displacement after the grasp: meters for translations, otherwise radians. */
};

/**
 * @brief Ranges that affordances are drawn from, in meters.
 */
struct AffordanceRanges {
  double radius_min, radius_max;           /**< Rotation: distance of the axis from the grasp. */
  double arc_length_min, arc_length_max;   /**< Rotation: radius times angle. */
  double travel_min, travel_max;           /**< Translation: distance along the axis. */
  double screw_radius;                     /**< Screw: distance of the axis from the grasp. */
  double screw_angle_min, screw_angle_max; /**< Screw: radians. */
  double screw_lead_min, screw_lead_max;   /**< Screw: distance along the axis per turn. */
};

/**
 * @brief How far a post-grasp motion got, in this order.
 */
enum class PostGraspResult { INCOMPLETE, JOINT_JUMP, JOINT_LIMITS, COLLISION, SUCCESS };

/**
 * @brief Plans and validates the post-grasp motion of an affordance from a configuration at the grasp, with every
 * solver. Returns one result per solver. Called from several threads at once.
 */
using PostGraspCheck =
    std::function<std::vector<PostGraspResult>(const moveit::core::RobotState &grasp_state, const Affordance &affordance)>;

/**
 * @brief An affordative task: grasp at the affordance reference (theta_grasp = 0), then move along the affordance.
 */
struct TaskQuery {
  GoalQuery grasp;
  Affordance affordance;
  int ik_solutions = 0;            /**< Distinct valid IK solutions at the grasp that the filter tried. */
  std::vector<int> nof_successful; /**< Per solver, from how many of them the post-grasp motion succeeds. */
};

/**
 * @brief How many task samples were rejected, and why.
 */
struct TaskCounts {
  RejectionCounts grasp; /**< The grasp has to meet the same criteria as a pose goal. */
  // Grasps that passed, but no IK solution and solver gives a valid post-grasp motion. Counted by the best result.
  int post_grasp_incomplete = 0;
  int post_grasp_joint_jump = 0;
  int post_grasp_joint_limits = 0;
  int post_grasp_collision = 0;
  int passed = 0;
};

/**
 * @brief A start configuration of the planning group with the one goal and the one task that are planned from it.
 */
struct Query {
  std::vector<double> start;
  StartCheck start_check;
  RejectionCounts goal_counts;
  GoalQuery goal;
  TaskCounts task_counts;
  std::optional<TaskQuery> task; /**< Not in every query file. */
};

/**
 * @brief Everything stored in a query file.
 */
struct QuerySet {
  std::string robot;
  std::string planning_group;
  std::string criteria_group; /**< Only written to the file, and only if it is not the planning group. */
  std::string base_frame;
  std::string ee_link;
  unsigned int seed = 0;
  StartCriteria criteria;
  std::vector<std::string> joint_names;          /**< Order of the group's joint values. */
  std::map<std::string, double> reference_state; /**< All variables of the robot, e.g. legs and gripper. */
  RejectionCounts start_counts;
  AffordanceRanges affordance_ranges{};
  std::vector<std::string> post_grasp_solvers; /**< Order of TaskQuery::nof_successful. */
  std::vector<Query> queries;
};

/**
 * @brief Parameters for sampleQueries.
 */
struct QuerySamplingInfo {
  std::string robot;
  std::string planning_group;
  std::string criteria_group; /**< The criteria apply to this group, which can be a part of the planning group. Starts are random
                                 for it, and have the other joints of the planning group at the reference state. */
  std::string base_frame;
  std::string ee_link;
  unsigned int seed;
  /** The manipulability thresholds are computed and overwritten. Without criteria, starts and goals only have to be
   * collision-free and within the joint limits. */
  std::optional<StartCriteria> criteria;
  double manipulability_percentile; /**< Of the collision-free random configurations, sets both thresholds. */
  int num_random_configs;           /**< Number of collision-free random configurations to draw. */
  int num_queries;                  /**< Each has its own start, goal and task. */
  Box box;
  RpyBounds rpy_bounds;
  int ik_attempts;           /**< IK seeds tried per goal before rejecting it. */
  int max_samples_per_goal;  /**< Gives up with an exception after this many samples. */
  bool sample_tasks;         /**< The affordance types take turns from query to query. */
  AffordanceRanges affordance_ranges;
  std::vector<std::string> post_grasp_solvers;
  PostGraspCheck check_post_grasp;
  int max_ik_solutions;      /**< Distinct IK solutions per grasp that the post-grasp motion is tried from. */
  int max_samples_per_task;  /**< Gives up with an exception after this many samples. */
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
 * @brief Draws an affordance for a grasp position: the axis direction is uniform over the sphere, and the axis passes the
 * grasp at the drawn radius in a uniform direction. Rotation angles are arc length over radius.
 */
Affordance sampleAffordance(const std::string &type, const Eigen::Vector3d &grasp, const AffordanceRanges &ranges,
                            std::mt19937 &gen);

/**
 * @brief Samples independent queries: a start, and a goal and a task around it. Gives the same result for the same seed.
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
                                       const Query &query);

} // namespace motion_planning_exp_utils

#endif // MOTION_PLANNING_EXP_UTILS_QUERY_SAMPLING_HPP_
