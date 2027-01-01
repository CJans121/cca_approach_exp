#include "motion_planning_exp_utils/query_sampling.hpp"
#include <algorithm>
#include <fstream>
#include <future>
#include <limits>
#include <optional>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace motion_planning_exp_utils {

namespace {

// Uniform over the joint limits, or over one turn for continuous joints
std::vector<double> sampleRandomConfiguration(const moveit::core::JointModelGroup *group, std::mt19937 &gen) {
  std::vector<double> q;
  for (const auto *bounds : group->getActiveJointModelsBounds()) {
    for (const auto &b : *bounds) {
      const double min = b.position_bounded_ ? b.min_position_ : -M_PI;
      const double max = b.position_bounded_ ? b.max_position_ : M_PI;
      q.push_back(std::uniform_real_distribution<>(min, max)(gen));
    }
  }
  return q;
}

moveit::core::RobotState withGroupPositions(const moveit::core::RobotState &reference,
                                            const moveit::core::JointModelGroup *group, const std::vector<double> &q) {
  moveit::core::RobotState state(reference);
  state.setJointGroupPositions(group, q);
  state.update();
  return state;
}

// IK from one seed without the solver's own random restarts, which cannot be seeded
bool solveIk(const moveit::core::RobotState &reference, const moveit::core::JointModelGroup *group,
             const std::string &base_frame, const std::string &ee_link, const Eigen::Isometry3d &goal,
             const std::vector<double> &seed, std::vector<double> &solution) {
  const auto solver = group->getSolverInstance();
  const Eigen::Isometry3d T_solver_base =
      reference.getGlobalLinkTransform(solver->getBaseFrame()).inverse() * reference.getGlobalLinkTransform(base_frame);
  const Eigen::Isometry3d T_ee_tip =
      reference.getGlobalLinkTransform(ee_link).inverse() * reference.getGlobalLinkTransform(solver->getTipFrame());
  const geometry_msgs::msg::Pose tip_goal = tf2::toMsg(Eigen::Isometry3d(T_solver_base * goal * T_ee_tip));

  moveit_msgs::msg::MoveItErrorCodes error;
  const double one_attempt = 1e-9; // seconds, i.e. time is up after the first attempt
  if (!solver->searchPositionIK(tip_goal, seed, one_attempt, solution, error))
    return false;

  const auto state = withGroupPositions(reference, group, solution);
  const auto pose_error = computePoseError(
      tf2::toMsg(goal), tf2::toMsg(Eigen::Isometry3d(state.getGlobalLinkTransform(base_frame).inverse() *
                                                     state.getGlobalLinkTransform(ee_link))));
  return pose_error.position < 1e-4 && pose_error.orientation < 1e-3;
}

void checkManipulability(const StartCriteria &criteria, StartCheck &check) {
  check.translational_manipulability_ok = check.manipulability.translational >= criteria.translational_manipulability;
  check.rotational_manipulability_ok = check.manipulability.rotational >= criteria.rotational_manipulability;
}

double percentile(std::vector<double> values, double percent) {
  const auto nth = values.begin() + static_cast<std::ptrdiff_t>(percent / 100.0 * (values.size() - 1));
  std::nth_element(values.begin(), nth, values.end());
  return *nth;
}

void countRejections(const StartCheck &check, RejectionCounts &counts) {
  counts.collision += !check.collision_free;
  counts.joint_margin += !check.joint_margin_ok;
  counts.self_clearance += !check.self_clearance_ok;
  counts.translational_manipulability += !check.translational_manipulability_ok;
  counts.rotational_manipulability += !check.rotational_manipulability_ok;
  counts.passed += check.passes();
}

YAML::Node toYaml(const RejectionCounts &c, bool goals) {
  YAML::Node n;
  n["samples"] = c.samples;
  if (goals)
    n["no_ik"] = c.no_ik;
  n["collision"] = c.collision;
  n["joint_margin"] = c.joint_margin;
  n["self_clearance"] = c.self_clearance;
  n["translational_manipulability"] = c.translational_manipulability;
  n["rotational_manipulability"] = c.rotational_manipulability;
  n["passed"] = c.passed;
  n.SetStyle(YAML::EmitterStyle::Flow);
  return n;
}

YAML::Node toYaml(const TaskCounts &c) {
  YAML::Node n;
  n["grasp"] = toYaml(c.grasp, true);
  n["post_grasp_incomplete"] = c.post_grasp_incomplete;
  n["post_grasp_joint_limits"] = c.post_grasp_joint_limits;
  n["post_grasp_collision"] = c.post_grasp_collision;
  n["passed"] = c.passed;
  n.SetStyle(YAML::EmitterStyle::Flow);
  return n;
}

YAML::Node toYaml(const std::vector<double> &values) {
  YAML::Node n(values);
  n.SetStyle(YAML::EmitterStyle::Flow);
  return n;
}

YAML::Node toYaml(const Eigen::Vector3d &v) { return toYaml(std::vector<double>{v.x(), v.y(), v.z()}); }

YAML::Node toYaml(const GoalQuery &goal) {
  const auto &p = goal.pose;
  YAML::Node n;
  n["pose"] = toYaml(std::vector<double>{p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y,
                                         p.orientation.z, p.orientation.w}); // x y z qx qy qz qw
  n["ik_solution"] = toYaml(goal.ik_solution);
  return n;
}

GoalQuery goalFromYaml(const YAML::Node &n) {
  const auto v = n["pose"].as<std::vector<double>>();
  GoalQuery goal;
  goal.pose.position.x = v.at(0);
  goal.pose.position.y = v.at(1);
  goal.pose.position.z = v.at(2);
  goal.pose.orientation.x = v.at(3);
  goal.pose.orientation.y = v.at(4);
  goal.pose.orientation.z = v.at(5);
  goal.pose.orientation.w = v.at(6);
  goal.ik_solution = n["ik_solution"].as<std::vector<double>>();
  return goal;
}

Eigen::Vector3d vectorFromYaml(const YAML::Node &n) {
  const auto v = n.as<std::vector<double>>();
  return {v.at(0), v.at(1), v.at(2)};
}

// Criteria met by at least one of the IK solutions of a goal
void addCheck(const StartCheck &check, StartCheck &any) {
  any.collision_free |= check.collision_free;
  any.joint_margin_ok |= check.joint_margin_ok;
  any.self_clearance_ok |= check.self_clearance_ok;
  any.translational_manipulability_ok |= check.translational_manipulability_ok;
  any.rotational_manipulability_ok |= check.rotational_manipulability_ok;
}

void countGoalRejection(const StartCheck &any, RejectionCounts &counts) {
  counts.collision += !any.collision_free;
  counts.joint_margin += !any.joint_margin_ok;
  counts.self_clearance += !any.self_clearance_ok;
  counts.translational_manipulability += !any.translational_manipulability_ok;
  counts.rotational_manipulability += !any.rotational_manipulability_ok;
}

Eigen::Vector3d sampleDirection(std::mt19937 &gen) {
  std::normal_distribution<> normal;
  const double x = normal(gen), y = normal(gen), z = normal(gen);
  return Eigen::Vector3d(x, y, z).normalized();
}

// Draws one grasp with an affordance and keeps it if the grasp meets the criteria of a pose goal and the post-grasp
// motion succeeds from at least one valid IK solution with at least one solver
std::optional<TaskQuery> sampleTask(const planning_scene::PlanningScene &scene,
                                    const moveit::core::RobotState &start_state, const QuerySamplingInfo &info,
                                    const StartCriteria &criteria, const std::vector<double> &start_joints,
                                    const Eigen::Isometry3d &ee_transform, const std::string &type, std::mt19937 &gen,
                                    TaskCounts &counts) {
  const auto *group = start_state.getJointModelGroup(info.planning_group);
  TaskQuery task;
  ++counts.grasp.samples;
  task.grasp.pose = sampleRandomPose(info.box, info.rpy_bounds, ee_transform, gen);
  Eigen::Isometry3d T_grasp;
  tf2::fromMsg(task.grasp.pose, T_grasp);
  task.affordance = sampleAffordance(type, T_grasp.translation(), info.affordance_ranges, gen);

  // Collect distinct valid IK solutions
  std::vector<moveit::core::RobotState> solutions;
  bool found_ik = false, passes = false;
  StartCheck any;
  for (int attempt = 0; attempt < info.ik_attempts; ++attempt) {
    if (passes && static_cast<int>(solutions.size()) >= info.max_ik_solutions)
      break;
    std::vector<double> q;
    const auto ik_seed = attempt == 0 ? start_joints : sampleRandomConfiguration(group, gen);
    if (!solveIk(start_state, group, info.base_frame, info.ee_link, T_grasp, ik_seed, q))
      continue;
    found_ik = true;
    const auto state = withGroupPositions(start_state, group, q);
    const bool duplicate = std::any_of(solutions.begin(), solutions.end(), [&](const auto &other) {
      const auto &joints = group->getActiveJointModels();
      return std::all_of(joints.begin(), joints.end(),
                         [&](const auto *joint) { return state.distance(other, joint) < 0.1; }); // radians
    });
    if (duplicate)
      continue;
    const auto check = checkStart(scene, state, info.planning_group, info.ee_link, criteria);
    addCheck(check, any);
    if (!check.collision_free || !state.satisfiesBounds(group))
      continue;
    const bool first_to_pass = check.passes() && !passes;
    if (first_to_pass) {
      passes = true;
      task.grasp.ik_solution = q;
    }
    if (first_to_pass || static_cast<int>(solutions.size()) < info.max_ik_solutions)
      solutions.push_back(state);
  }
  if (!found_ik) {
    ++counts.grasp.no_ik;
    return std::nullopt;
  }
  if (!passes) {
    countGoalRejection(any, counts.grasp);
    return std::nullopt;
  }
  ++counts.grasp.passed;

  // Affordance filter
  std::vector<std::future<std::vector<PostGraspResult>>> futures;
  for (const auto &state : solutions)
    futures.push_back(std::async(std::launch::async, info.check_post_grasp, std::cref(state), std::cref(task.affordance)));
  task.ik_solutions = static_cast<int>(solutions.size());
  task.nof_successful.assign(info.post_grasp_solvers.size(), 0);
  PostGraspResult best = PostGraspResult::INCOMPLETE;
  for (auto &future : futures) {
    const auto results = future.get();
    for (size_t i = 0; i < results.size(); ++i) {
      task.nof_successful.at(i) += results[i] == PostGraspResult::SUCCESS;
      best = std::max(best, results[i]);
    }
  }
  counts.post_grasp_incomplete += best == PostGraspResult::INCOMPLETE;
  counts.post_grasp_joint_limits += best == PostGraspResult::JOINT_LIMITS;
  counts.post_grasp_collision += best == PostGraspResult::COLLISION;
  counts.passed += best == PostGraspResult::SUCCESS;
  return best == PostGraspResult::SUCCESS ? std::make_optional(task) : std::nullopt;
}

} // namespace

double computeJointMargin(const moveit::core::RobotState &state, const moveit::core::JointModelGroup *group) {
  double margin = 0.5;
  for (const auto *joint : group->getActiveJointModels()) {
    const auto &b = joint->getVariableBounds()[0];
    if (!b.position_bounded_)
      continue;
    const double q = state.getVariablePosition(joint->getFirstVariableIndex());
    margin = std::min(margin, std::min(q - b.min_position_, b.max_position_ - q) / (b.max_position_ - b.min_position_));
  }
  return margin;
}

double computeSelfClearance(const planning_scene::PlanningScene &scene, const moveit::core::RobotState &state,
                            const std::string &group,
                            const std::vector<std::pair<std::string, std::string>> &ignored_pairs) {
  collision_detection::AllowedCollisionMatrix acm(scene.getAllowedCollisionMatrix());
  for (const auto &[link1, link2] : ignored_pairs)
    acm.setEntry(link1, link2, true);

  collision_detection::DistanceRequest request;
  collision_detection::DistanceResult result;
  request.acm = &acm;
  request.group_name = group;
  request.enableGroup(scene.getRobotModel()); // Only pairs with a link moved by the group
  scene.getCollisionEnvUnpadded()->distanceSelf(request, result, state);
  return result.minimum_distance.distance;
}

Manipulability computeManipulability(const moveit::core::RobotState &state, const moveit::core::JointModelGroup *group,
                             const std::string &link_name) {
  Eigen::MatrixXd jacobian;
  if (!state.getJacobian(group, state.getLinkModel(link_name), Eigen::Vector3d::Zero(), jacobian))
    throw std::runtime_error("Could not compute the Jacobian at " + link_name);
  const auto index = [](const Eigen::MatrixXd &J) { return std::sqrt(std::max(0.0, (J * J.transpose()).determinant())); };
  return {index(jacobian.topRows(3)), index(jacobian.bottomRows(3))};
}

StartCheck checkStart(const planning_scene::PlanningScene &scene, const moveit::core::RobotState &state,
                      const std::string &group, const std::string &link_name, const StartCriteria &criteria) {
  const auto *joint_model_group = state.getJointModelGroup(group);
  collision_detection::CollisionRequest request;
  collision_detection::CollisionResult result;
  scene.checkCollision(request, result, state);

  StartCheck check;
  check.collision_free = !result.collision;
  check.joint_margin = computeJointMargin(state, joint_model_group);
  check.self_clearance = computeSelfClearance(scene, state, group, criteria.self_clearance_ignored_pairs);
  check.manipulability = computeManipulability(state, joint_model_group, link_name);
  check.joint_margin_ok = check.joint_margin >= criteria.joint_margin;
  check.self_clearance_ok = check.self_clearance >= criteria.self_clearance;
  checkManipulability(criteria, check);
  return check;
}

Affordance sampleAffordance(const std::string &type, const Eigen::Vector3d &grasp, const AffordanceRanges &ranges,
                            std::mt19937 &gen) {
  const auto uniform = [&gen](double min, double max) { return std::uniform_real_distribution<>(min, max)(gen); };
  Affordance affordance;
  affordance.type = type;
  affordance.axis = sampleDirection(gen);
  affordance.location = grasp; // Does not matter for translations
  if (type == "translation") {
    affordance.displacement = uniform(ranges.travel_min, ranges.travel_max);
    return affordance;
  }
  if (type != "rotation" && type != "screw")
    throw std::runtime_error("Unknown affordance type: " + type);

  double radius;
  if (type == "screw") {
    radius = ranges.screw_radius;
    affordance.displacement = uniform(ranges.screw_angle_min, ranges.screw_angle_max);
    affordance.pitch = uniform(ranges.screw_lead_min, ranges.screw_lead_max) / (2.0 * M_PI);
  } else {
    radius = uniform(ranges.radius_min, ranges.radius_max);
    affordance.displacement = uniform(ranges.arc_length_min, ranges.arc_length_max) / radius;
  }
  affordance.location += radius * affordance.axis.cross(sampleDirection(gen)).normalized();
  return affordance;
}

QuerySet sampleQueries(const planning_scene::PlanningScene &scene, const moveit::core::RobotState &reference_state,
                       const QuerySamplingInfo &info) {
  const auto logger = rclcpp::get_logger("query_sampling");
  const auto *group = reference_state.getJointModelGroup(info.planning_group);
  if (!group || !group->getSolverInstance())
    throw std::runtime_error("No planning group with an IK solver named " + info.planning_group);

  QuerySet queries;
  queries.robot = info.robot;
  queries.planning_group = info.planning_group;
  queries.base_frame = info.base_frame;
  queries.ee_link = info.ee_link;
  queries.seed = info.seed;
  queries.joint_names = group->getActiveJointModelNames();
  for (const auto &name : reference_state.getVariableNames())
    queries.reference_state[name] = reference_state.getVariablePosition(name);

  // Draw random configurations and measure them
  std::mt19937 start_gen(info.seed);
  std::vector<std::vector<double>> configs;
  std::vector<StartCheck> checks;
  std::vector<double> translational, rotational; // Manipulabilities of the collision-free ones
  while (static_cast<int>(translational.size()) < info.num_random_configs) {
    configs.push_back(sampleRandomConfiguration(group, start_gen));
    checks.push_back(checkStart(scene, withGroupPositions(reference_state, group, configs.back()), info.planning_group,
                                info.ee_link, info.criteria));
    if (checks.back().collision_free) {
      translational.push_back(checks.back().manipulability.translational);
      rotational.push_back(checks.back().manipulability.rotational);
    }
  }

  // Set the manipulability thresholds
  queries.criteria = info.criteria;
  queries.criteria.translational_manipulability = percentile(translational, info.manipulability_percentile);
  queries.criteria.rotational_manipulability = percentile(rotational, info.manipulability_percentile);

  queries.affordance_ranges = info.affordance_ranges;
  queries.post_grasp_solvers = info.post_grasp_solvers;

  // Nominal starts that meet the criteria come first
  for (const auto &[name, q] : info.nominal_starts) {
    StartQuery start;
    start.name = name;
    start.joints = q;
    start.check = checkStart(scene, withGroupPositions(reference_state, group, q), info.planning_group, info.ee_link,
                             queries.criteria);
    RCLCPP_INFO(logger,
                "Nominal start %s %s: margin %.1f%%, self-clearance %.1f cm, manipulability %.4f (translational) and "
                "%.4f (rotational)",
                name.c_str(), start.check.passes() ? "passes" : "is rejected", 100.0 * start.check.joint_margin,
                100.0 * start.check.self_clearance, start.check.manipulability.translational,
                start.check.manipulability.rotational);
    if (start.check.passes() && static_cast<int>(queries.starts.size()) < info.num_starts)
      queries.starts.push_back(start);
  }

  // Then the first random configurations that do
  int random_starts = 0;
  for (size_t i = 0; i < configs.size(); ++i) {
    checkManipulability(queries.criteria, checks[i]);
    ++queries.start_counts.samples;
    countRejections(checks[i], queries.start_counts);
    if (checks[i].passes() && static_cast<int>(queries.starts.size()) < info.num_starts) {
      StartQuery start;
      start.name = "rand" + std::to_string(++random_starts);
      start.joints = configs[i];
      start.check = checks[i];
      queries.starts.push_back(start);
    }
  }
  if (static_cast<int>(queries.starts.size()) < info.num_starts)
    throw std::runtime_error("Too few random configurations meet the start criteria");

  // Goals around the EE of each start
  for (size_t s = 0; s < queries.starts.size(); ++s) {
    auto &start = queries.starts[s];
    std::seed_seq seed{info.seed, static_cast<unsigned int>(s + 1)}; // Independent of the other starts
    std::mt19937 goal_gen(seed);
    const auto start_state = withGroupPositions(reference_state, group, start.joints);
    const Eigen::Isometry3d ee_transform = start_state.getGlobalLinkTransform(info.base_frame).inverse() *
                                           start_state.getGlobalLinkTransform(info.ee_link);
    auto &counts = start.goal_counts;

    while (static_cast<int>(start.goals.size()) < info.num_goals) {
      if (counts.samples >= info.num_goals * info.max_samples_per_goal)
        throw std::runtime_error("Too few reachable goals around start " + start.name);
      ++counts.samples;

      GoalQuery goal;
      goal.pose = sampleRandomPose(info.box, info.rpy_bounds, ee_transform, goal_gen);
      Eigen::Isometry3d T_goal;
      tf2::fromMsg(goal.pose, T_goal);

      bool found_ik = false;
      StartCheck any; // Criteria met by at least one of the IK solutions
      bool passes = false;
      for (int attempt = 0; attempt < info.ik_attempts && !passes; ++attempt) {
        const auto ik_seed = attempt == 0 ? start.joints : sampleRandomConfiguration(group, goal_gen);
        if (!solveIk(start_state, group, info.base_frame, info.ee_link, T_goal, ik_seed, goal.ik_solution))
          continue;
        found_ik = true;
        const auto check = checkStart(scene, withGroupPositions(start_state, group, goal.ik_solution),
                                      info.planning_group, info.ee_link, queries.criteria);
        addCheck(check, any);
        passes = check.passes();
      }

      if (passes) {
        ++counts.passed;
        start.goals.push_back(goal);
      } else if (!found_ik) {
        ++counts.no_ik;
      } else {
        countGoalRejection(any, counts);
      }
    }
    RCLCPP_INFO(logger, "Start %s: %d goals from %d samples", start.name.c_str(), counts.passed, counts.samples);
  }

  // Tasks. After the goals of all starts, because KDL draws from the global std::rand() when it is stuck, so that goals would
  // otherwise depend on the tasks before them.
  for (size_t s = 0; s < queries.starts.size() && info.num_tasks > 0; ++s) {
    auto &start = queries.starts[s];
    const auto start_state = withGroupPositions(reference_state, group, start.joints);
    const Eigen::Isometry3d ee_transform = start_state.getGlobalLinkTransform(info.base_frame).inverse() *
                                           start_state.getGlobalLinkTransform(info.ee_link);
    std::seed_seq task_seed{info.seed, static_cast<unsigned int>(s + 1), 1u};
    std::mt19937 task_gen(task_seed);
    const std::vector<std::string> types = {"rotation", "translation", "screw"};
    for (int t = 0; t < info.num_tasks; ++t) {
      const auto &type = types[t % types.size()];
      std::optional<TaskQuery> task;
      for (int i = 0; i < info.max_samples_per_task && !task; ++i)
        task = sampleTask(scene, start_state, info, queries.criteria, start.joints, ee_transform, type, task_gen,
                          start.task_counts[type]);
      if (!task)
        throw std::runtime_error("No feasible " + type + " found around start " + start.name);
      start.tasks.push_back(*task);
    }
    for (const auto &[type, c] : start.task_counts)
      RCLCPP_INFO(logger, "Start %s: %d %s tasks from %d samples", start.name.c_str(), c.passed, type.c_str(),
                  c.grasp.samples);
  }
  return queries;
}

void writeQueries(const QuerySet &queries, const std::string &path) {
  YAML::Node root;
  root["robot"] = queries.robot;
  root["planning_group"] = queries.planning_group;
  root["base_frame"] = queries.base_frame;
  root["ee_link"] = queries.ee_link;
  root["seed"] = queries.seed;
  root["criteria"]["joint_margin"] = queries.criteria.joint_margin;
  root["criteria"]["self_clearance"] = queries.criteria.self_clearance;
  root["criteria"]["translational_manipulability"] = queries.criteria.translational_manipulability;
  root["criteria"]["rotational_manipulability"] = queries.criteria.rotational_manipulability;
  for (const auto &[link1, link2] : queries.criteria.self_clearance_ignored_pairs)
    root["criteria"]["self_clearance_ignored_pairs"].push_back(std::vector<std::string>{link1, link2});
  const auto &ranges = queries.affordance_ranges;
  root["affordance_ranges"]["radius"] = toYaml(std::vector<double>{ranges.radius_min, ranges.radius_max});
  root["affordance_ranges"]["arc_length"] = toYaml(std::vector<double>{ranges.arc_length_min, ranges.arc_length_max});
  root["affordance_ranges"]["travel"] = toYaml(std::vector<double>{ranges.travel_min, ranges.travel_max});
  root["affordance_ranges"]["screw_radius"] = ranges.screw_radius;
  root["affordance_ranges"]["screw_angle"] = toYaml(std::vector<double>{ranges.screw_angle_min, ranges.screw_angle_max});
  root["affordance_ranges"]["screw_lead"] = toYaml(std::vector<double>{ranges.screw_lead_min, ranges.screw_lead_max});
  root["joint_names"] = queries.joint_names;
  root["joint_names"].SetStyle(YAML::EmitterStyle::Flow);
  root["reference_state"] = queries.reference_state;
  root["rejected_start_samples"] = toYaml(queries.start_counts, false);
  for (const auto &start : queries.starts) {
    YAML::Node s;
    s["name"] = start.name;
    s["joints"] = toYaml(start.joints);
    s["joint_margin"] = start.check.joint_margin;
    s["self_clearance"] = start.check.self_clearance;
    s["translational_manipulability"] = start.check.manipulability.translational;
    s["rotational_manipulability"] = start.check.manipulability.rotational;
    s["rejected_goal_samples"] = toYaml(start.goal_counts, true);
    for (const auto &goal : start.goals)
      s["goals"].push_back(toYaml(goal));
    for (const auto &[type, counts] : start.task_counts)
      s["rejected_task_samples"][type] = toYaml(counts);
    for (const auto &task : start.tasks) {
      YAML::Node t;
      t["grasp"] = toYaml(task.grasp);
      const auto &a = task.affordance;
      t["affordance"]["type"] = a.type;
      t["affordance"]["axis"] = toYaml(a.axis);
      t["affordance"]["location"] = toYaml(a.location);
      t["affordance"]["pitch"] = a.pitch;
      t["affordance"]["displacement"] = a.displacement;
      t["ik_solutions"] = task.ik_solutions;
      for (size_t i = 0; i < task.nof_successful.size(); ++i)
        t["successful_post_grasps"][queries.post_grasp_solvers.at(i)] = task.nof_successful[i];
      s["tasks"].push_back(t);
    }
    root["starts"].push_back(s);
  }

  std::ofstream file(path);
  YAML::Emitter emitter(file);
  emitter.SetDoublePrecision(std::numeric_limits<double>::max_digits10);
  emitter << root;
  file << "\n";
  file.flush();
  if (!file)
    throw std::runtime_error("Could not write query file " + path);
}

QuerySet readQueries(const std::string &path) {
  const YAML::Node root = YAML::LoadFile(path);
  QuerySet queries;
  queries.robot = root["robot"].as<std::string>();
  queries.planning_group = root["planning_group"].as<std::string>();
  queries.base_frame = root["base_frame"].as<std::string>();
  queries.ee_link = root["ee_link"].as<std::string>();
  queries.seed = root["seed"].as<unsigned int>();
  queries.criteria.joint_margin = root["criteria"]["joint_margin"].as<double>();
  queries.criteria.self_clearance = root["criteria"]["self_clearance"].as<double>();
  queries.criteria.translational_manipulability = root["criteria"]["translational_manipulability"].as<double>();
  queries.criteria.rotational_manipulability = root["criteria"]["rotational_manipulability"].as<double>();
  for (const auto &pair : root["criteria"]["self_clearance_ignored_pairs"])
    queries.criteria.self_clearance_ignored_pairs.emplace_back(pair[0].as<std::string>(), pair[1].as<std::string>());
  queries.joint_names = root["joint_names"].as<std::vector<std::string>>();
  queries.reference_state = root["reference_state"].as<std::map<std::string, double>>();
  for (const auto &s : root["starts"]) {
    StartQuery start;
    start.name = s["name"].as<std::string>();
    start.joints = s["joints"].as<std::vector<double>>();
    for (const auto &g : s["goals"])
      start.goals.push_back(goalFromYaml(g));
    for (const auto &t : s["tasks"]) {
      TaskQuery task;
      task.grasp = goalFromYaml(t["grasp"]);
      task.affordance.type = t["affordance"]["type"].as<std::string>();
      task.affordance.axis = vectorFromYaml(t["affordance"]["axis"]);
      task.affordance.location = vectorFromYaml(t["affordance"]["location"]);
      task.affordance.pitch = t["affordance"]["pitch"].as<double>();
      task.affordance.displacement = t["affordance"]["displacement"].as<double>();
      start.tasks.push_back(task);
    }
    queries.starts.push_back(start);
  }
  return queries;
}

moveit::core::RobotState getStartState(const moveit::core::RobotModelConstPtr &model, const QuerySet &queries,
                                       const StartQuery &start) {
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  for (const auto &[name, value] : queries.reference_state)
    state.setVariablePosition(name, value);
  for (size_t i = 0; i < queries.joint_names.size(); ++i)
    state.setVariablePosition(queries.joint_names[i], start.joints.at(i));
  state.update();
  return state;
}

} // namespace motion_planning_exp_utils
