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
  n["post_grasp_joint_jump"] = c.post_grasp_joint_jump;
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
    const auto check = checkStart(scene, state, info.criteria_group, info.ee_link, criteria);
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
  counts.post_grasp_joint_jump += best == PostGraspResult::JOINT_JUMP;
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
  const auto *criteria_group = reference_state.getJointModelGroup(info.criteria_group);
  if (!criteria_group)
    throw std::runtime_error("No planning group named " + info.criteria_group);

  QuerySet queries;
  queries.robot = info.robot;
  queries.planning_group = info.planning_group;
  queries.criteria_group = info.criteria_group;
  queries.base_frame = info.base_frame;
  queries.ee_link = info.ee_link;
  queries.seed = info.seed;
  queries.joint_names = group->getActiveJointModelNames();
  for (const auto &name : reference_state.getVariableNames())
    queries.reference_state[name] = reference_state.getVariablePosition(name);

  // Without criteria, this leaves only collisions and joint limits
  queries.criteria = info.criteria.value_or(StartCriteria{.joint_margin = 0.0, .self_clearance = 0.0});

  // Draw random configurations and measure them
  std::mt19937 start_gen(info.seed);
  std::vector<std::vector<double>> configs;
  std::vector<StartCheck> checks;
  std::vector<double> translational, rotational; // Manipulabilities of the collision-free ones
  while (static_cast<int>(translational.size()) < info.num_random_configs) {
    const auto state =
        withGroupPositions(reference_state, criteria_group, sampleRandomConfiguration(criteria_group, start_gen));
    state.copyJointGroupPositions(group, configs.emplace_back());
    checks.push_back(checkStart(scene, state, info.criteria_group, info.ee_link, queries.criteria));
    if (checks.back().collision_free) {
      translational.push_back(checks.back().manipulability.translational);
      rotational.push_back(checks.back().manipulability.rotational);
    }
  }

  // Set the manipulability thresholds
  if (info.criteria) {
    queries.criteria.translational_manipulability = percentile(translational, info.manipulability_percentile);
    queries.criteria.rotational_manipulability = percentile(rotational, info.manipulability_percentile);
  }

  queries.affordance_ranges = info.affordance_ranges;
  queries.post_grasp_solvers = info.post_grasp_solvers;

  // The first random configurations that meet the criteria are the starts
  for (size_t i = 0; i < configs.size(); ++i) {
    checkManipulability(queries.criteria, checks[i]);
    ++queries.start_counts.samples;
    countRejections(checks[i], queries.start_counts);
    if (checks[i].passes() && static_cast<int>(queries.queries.size()) < info.num_queries) {
      Query query;
      query.start = configs[i];
      query.start_check = checks[i];
      queries.queries.push_back(query);
    }
  }
  if (static_cast<int>(queries.queries.size()) < info.num_queries)
    throw std::runtime_error("Too few random configurations meet the start criteria");

  // One goal around the EE of each start
  for (size_t i = 0; i < queries.queries.size(); ++i) {
    auto &query = queries.queries[i];
    std::seed_seq seed{info.seed, static_cast<unsigned int>(i + 1)}; // Independent of the other queries
    std::mt19937 goal_gen(seed);
    const auto start_state = withGroupPositions(reference_state, group, query.start);
    const Eigen::Isometry3d ee_transform = start_state.getGlobalLinkTransform(info.base_frame).inverse() *
                                           start_state.getGlobalLinkTransform(info.ee_link);
    auto &counts = query.goal_counts;

    while (counts.passed == 0) {
      if (counts.samples >= info.max_samples_per_goal)
        throw std::runtime_error("No reachable goal found for query " + std::to_string(i));
      ++counts.samples;

      query.goal.pose = sampleRandomPose(info.box, info.rpy_bounds, ee_transform, goal_gen);
      Eigen::Isometry3d T_goal;
      tf2::fromMsg(query.goal.pose, T_goal);

      bool found_ik = false;
      StartCheck any; // Criteria met by at least one of the IK solutions
      bool passes = false;
      for (int attempt = 0; attempt < info.ik_attempts && !passes; ++attempt) {
        const auto ik_seed = attempt == 0 ? query.start : sampleRandomConfiguration(group, goal_gen);
        if (!solveIk(start_state, group, info.base_frame, info.ee_link, T_goal, ik_seed, query.goal.ik_solution))
          continue;
        found_ik = true;
        const auto check = checkStart(scene, withGroupPositions(start_state, group, query.goal.ik_solution),
                                      info.criteria_group, info.ee_link, queries.criteria);
        addCheck(check, any);
        passes = check.passes();
      }

      if (passes)
        ++counts.passed;
      else if (!found_ik)
        ++counts.no_ik;
      else
        countGoalRejection(any, counts);
    }
  }

  // One task per start. After all goals, because KDL draws from the global std::rand() when it is stuck, so that goals would
  // otherwise depend on the tasks before them.
  const std::vector<std::string> types = {"rotation", "translation", "screw"};
  for (size_t i = 0; i < queries.queries.size() && info.sample_tasks; ++i) {
    auto &query = queries.queries[i];
    const auto start_state = withGroupPositions(reference_state, group, query.start);
    const Eigen::Isometry3d ee_transform = start_state.getGlobalLinkTransform(info.base_frame).inverse() *
                                           start_state.getGlobalLinkTransform(info.ee_link);
    std::seed_seq task_seed{info.seed, static_cast<unsigned int>(i + 1), 1u};
    std::mt19937 task_gen(task_seed);
    const auto &type = types[i % types.size()];
    for (int sample = 0; sample < info.max_samples_per_task && !query.task; ++sample)
      query.task = sampleTask(scene, start_state, info, queries.criteria, query.start, ee_transform, type, task_gen,
                              query.task_counts);
    if (!query.task)
      throw std::runtime_error("No feasible " + type + " found for query " + std::to_string(i));
    RCLCPP_INFO(logger, "Query %zu: %s task from %d samples", i, type.c_str(), query.task_counts.grasp.samples);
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
  if (queries.criteria_group != queries.planning_group)
    root["criteria"]["group"] = queries.criteria_group;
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
  for (const auto &query : queries.queries) {
    YAML::Node q;
    q["start"] = toYaml(query.start);
    q["joint_margin"] = query.start_check.joint_margin;
    q["self_clearance"] = query.start_check.self_clearance;
    q["translational_manipulability"] = query.start_check.manipulability.translational;
    q["rotational_manipulability"] = query.start_check.manipulability.rotational;
    q["rejected_goal_samples"] = toYaml(query.goal_counts, true);
    q["goal"] = toYaml(query.goal);
    if (query.task) {
      q["rejected_task_samples"] = toYaml(query.task_counts);
      YAML::Node t;
      t["grasp"] = toYaml(query.task->grasp);
      const auto &a = query.task->affordance;
      t["affordance"]["type"] = a.type;
      t["affordance"]["axis"] = toYaml(a.axis);
      t["affordance"]["location"] = toYaml(a.location);
      t["affordance"]["pitch"] = a.pitch;
      t["affordance"]["displacement"] = a.displacement;
      t["ik_solutions"] = query.task->ik_solutions;
      for (size_t i = 0; i < query.task->nof_successful.size(); ++i)
        t["successful_post_grasps"][queries.post_grasp_solvers.at(i)] = query.task->nof_successful[i];
      q["task"] = t;
    }
    root["queries"].push_back(q);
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
  for (const auto &q : root["queries"]) {
    Query query;
    query.start = q["start"].as<std::vector<double>>();
    query.goal = goalFromYaml(q["goal"]);
    if (const auto t = q["task"]) {
      TaskQuery task;
      task.grasp = goalFromYaml(t["grasp"]);
      task.affordance.type = t["affordance"]["type"].as<std::string>();
      task.affordance.axis = vectorFromYaml(t["affordance"]["axis"]);
      task.affordance.location = vectorFromYaml(t["affordance"]["location"]);
      task.affordance.pitch = t["affordance"]["pitch"].as<double>();
      task.affordance.displacement = t["affordance"]["displacement"].as<double>();
      query.task = task;
    }
    queries.queries.push_back(query);
  }
  return queries;
}

moveit::core::RobotState getStartState(const moveit::core::RobotModelConstPtr &model, const QuerySet &queries,
                                       const Query &query) {
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  for (const auto &[name, value] : queries.reference_state)
    state.setVariablePosition(name, value);
  for (size_t i = 0; i < queries.joint_names.size(); ++i)
    state.setVariablePosition(queries.joint_names[i], query.start.at(i));
  state.update();
  return state;
}

} // namespace motion_planning_exp_utils
