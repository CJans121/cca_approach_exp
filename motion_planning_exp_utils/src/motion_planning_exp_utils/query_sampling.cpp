#include "motion_planning_exp_utils/query_sampling.hpp"
#include <algorithm>
#include <fstream>
#include <limits>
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

YAML::Node toYaml(const std::vector<double> &values) {
  YAML::Node n(values);
  n.SetStyle(YAML::EmitterStyle::Flow);
  return n;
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
        any.collision_free |= check.collision_free;
        any.joint_margin_ok |= check.joint_margin_ok;
        any.self_clearance_ok |= check.self_clearance_ok;
        any.translational_manipulability_ok |= check.translational_manipulability_ok;
        any.rotational_manipulability_ok |= check.rotational_manipulability_ok;
        passes = check.passes();
      }

      if (passes) {
        ++counts.passed;
        start.goals.push_back(goal);
      } else if (!found_ik) {
        ++counts.no_ik;
      } else {
        counts.collision += !any.collision_free;
        counts.joint_margin += !any.joint_margin_ok;
        counts.self_clearance += !any.self_clearance_ok;
        counts.translational_manipulability += !any.translational_manipulability_ok;
        counts.rotational_manipulability += !any.rotational_manipulability_ok;
      }
    }
    RCLCPP_INFO(logger, "Start %s: %d goals from %d samples", start.name.c_str(), counts.passed, counts.samples);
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
    for (const auto &goal : start.goals) {
      const auto &p = goal.pose;
      YAML::Node g;
      g["pose"] = toYaml(std::vector<double>{p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y,
                                             p.orientation.z, p.orientation.w}); // x y z qx qy qz qw
      g["ik_solution"] = toYaml(goal.ik_solution);
      s["goals"].push_back(g);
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
    for (const auto &g : s["goals"]) {
      const auto v = g["pose"].as<std::vector<double>>();
      GoalQuery goal;
      goal.pose.position.x = v.at(0);
      goal.pose.position.y = v.at(1);
      goal.pose.position.z = v.at(2);
      goal.pose.orientation.x = v.at(3);
      goal.pose.orientation.y = v.at(4);
      goal.pose.orientation.z = v.at(5);
      goal.pose.orientation.w = v.at(6);
      goal.ik_solution = g["ik_solution"].as<std::vector<double>>();
      start.goals.push_back(goal);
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
