///////////////////////////////////////////////////////////////////////////////
//      Title     : cca_exp_node.cpp
//      Project   : cca_approach_exp
//      Created   : Winter 2026
//      Author    : Crasun Jans
///////////////////////////////////////////////////////////////////////////////
//
// Experiment driver for the unified-planner paper. One executable, four modes (ROS parameter `mode`):
//
//   sample         Draw start configurations, pose goals (E1/E3) and affordative post-grasp tasks (E2) with a fixed
//                  seed and save them to a YAML query file. All other modes read this file, so every method and
//                  every rerun sees exactly the same queries.
//   pose_goal      E1: CCA-Approach vs. the OMPL planners and the Cartesian planners (computeCartesianPath, Pilz LIN).
//   full_sequence  E2: unified (approach + post-grasp in the closed-chain model, LC-IK) vs. MoveIt approach followed
//                  by CCA post-grasp with projection (baseline [2]) or with LC-IK, for every OMPL planner.
//   gamma          E3: CCA-Approach on the E1 pose goals, swept over approach_gamma.
//
// Every trajectory from every method is checked by the same validator (joint limits and self-collision in a MoveIt
// planning scene, on a path resampled to a fixed joint step). time_s is the wall clock around the planner call plus
// that validation; plan_time_s is the planner call alone. The node writes raw, long-format results only (one row per query, method, planner and phase); all summaries
// are computed in Python (scripts/analyze_experiments.py).
//
// CCA is called through the cc_affordance_planner library directly (not cca_ros::CcaRos::plan) so that the result
// distinguishes IK non-convergence (PARTIAL/UNSET trajectories) from validation failures. cca_ros is used only to load
// the robot's screw model from the cca_<robot>_description.yaml parameters.
///////////////////////////////////////////////////////////////////////////////

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <affordance_util/affordance_util.hpp>
#include <algorithm>
#include <cc_affordance_planner/cc_affordance_planner.hpp>
#include <cc_affordance_planner/cc_affordance_planner_interface.hpp>
#include <cca_ros/cca_ros.hpp>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <optional>
#include <random>
#include <random_numbers/random_numbers.h>
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tf2_eigen/tf2_eigen.hpp>
#include <thread>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace cca_exp
{

using MoveGroup = moveit::planning_interface::MoveGroupInterface;
using Clock = std::chrono::steady_clock;

///------------------------------------------------------------------------------------------------------------------///
/// Parameters
///------------------------------------------------------------------------------------------------------------------///

struct Params
{
    // General
    std::string mode;          // sample | pose_goal | full_sequence | gamma
    std::string robot_name;    // label written to the results, e.g. spot_arm, kinova_gen3
    std::string query_file;    // YAML written by `sample`, read by the other modes
    std::string output_dir;    // results CSVs go here
    std::string results_tag;   // appended to the results file name
    int seed;

    // Robot / MoveIt
    std::string planning_group;     // MoveIt planning group
    std::string cca_planning_group; // planning group name in the cca description yaml
    std::string moveit_namespace;   // e.g. /spot_moveit, or "" for the Kinova
    std::string base_frame;         // defaults to the CCA reference frame
    std::string ee_link;            // defaults to the CCA tool frame
    std::vector<std::string> ompl_planner_ids;
    double planning_time;
    double goal_position_tolerance;
    double goal_orientation_tolerance;

    // Cartesian planners (E1)
    bool run_compute_cartesian_path;
    double cartesian_eef_step;
    double cartesian_jump_threshold;
    bool run_pilz_lin;
    std::string pilz_pipeline_id;
    double pilz_velocity_scaling;
    double pilz_acceleration_scaling;

    // CCA
    double approach_gamma;
    std::vector<double> gamma_sweep;
    int approach_trajectory_density;
    int post_grasp_trajectory_density;
    std::string post_grasp_vir_screw_order; // NONE (rigid grasp) by default
    double cca_accuracy;
    double cca_closure_err_threshold_ang;
    double cca_closure_err_threshold_lin;
    int lc_ik_max_itr;          // LC-IK iteration budget per point
    int projection_ik_max_itr;  // projection (baseline [2]) iteration budget per point
    std::string projection_update_method; // INVERSE | TRANSPOSE | BEST

    // Validation and metrics
    double validation_max_joint_step; // rad, path is resampled to this step before validation
    double metric_max_joint_step;     // rad, path is resampled to this step before EE path lengths

    // Sampling
    int num_starts;
    int pose_goals_per_start;
    int tasks_per_start;
    bool use_fixed_starts;                  // use start_configs_flat instead of random starts
    std::vector<double> start_configs_flat; // fixed start configurations (num_starts x dof, MoveIt order)
    std::vector<double> box_min;            // [x, y, z] offsets in the EE frame at the start configuration
    std::vector<double> box_max;
    std::vector<double> rpy_min; // [roll, pitch, yaw]
    std::vector<double> rpy_max;
    double ik_timeout;
    int ik_solutions_per_grasp; // K distinct IK solutions tried by the affordance filter
    double ik_distinct_threshold; // rad, L-inf distance for two IK solutions to count as distinct
    int max_samples_per_query;
    int affordance_tries_per_grasp;
    double aff_location_min, aff_location_max; // axis distance from the grasp point (m)
    double aff_rotation_min, aff_rotation_max; // |goal| for rotation and screw (rad)
    double aff_translation_min, aff_translation_max; // |goal| for translation (m)
    double aff_pitch_min, aff_pitch_max; // screw pitch (m/rad)
    std::vector<std::string> aff_types; // subset of rotation, translation, screw
};

// Declares the parameter on first use (taking the launch file's value if given) and returns it. The node does not
// auto-declare parameter overrides, because cca_ros::CcaRos::get_planning_group_info_map declares the
// cca_planning_group_info.* parameters itself and would fail on already-declared ones.
template <typename T> T param(const rclcpp::Node::SharedPtr &node, const std::string &name, const T &default_value)
{
    if (!node->has_parameter(name))
    {
        return node->declare_parameter<T>(name, default_value);
    }
    return node->get_parameter(name).get_value<T>();
}

Params loadParams(const rclcpp::Node::SharedPtr &node)
{
    Params p;
    const std::string e = "exp.";
    p.mode = param<std::string>(node, e + "mode", "pose_goal");
    p.robot_name = param<std::string>(node, e + "robot_name", "robot");
    // query_file and output_dir come only from the launch arguments (not the YAML configs), so the command line
    // decides them; ROS gives the YAML files precedence over launch-file parameter overrides here.
    p.output_dir = param<std::string>(node, e + "output_dir", "/tmp/cca_exp_results");
    p.query_file = param<std::string>(node, e + "query_file", "");
    if (p.query_file.empty())
    {
        p.query_file = p.output_dir + "/queries_" + p.robot_name + ".yaml";
    }
    p.results_tag = param<std::string>(node, e + "results_tag", "");
    p.seed = param<int>(node, e + "seed", 1);

    p.planning_group = param<std::string>(node, e + "planning_group", "arm");
    p.cca_planning_group = param<std::string>(node, e + "cca_planning_group", p.planning_group);
    p.moveit_namespace = param<std::string>(node, e + "moveit_namespace", "");
    p.base_frame = param<std::string>(node, e + "base_frame", "");
    p.ee_link = param<std::string>(node, e + "ee_link", "");
    p.ompl_planner_ids = param<std::vector<std::string>>(node, e + "ompl_planner_ids",
                                                         {"RRT", "RRTstar", "RRTConnect", "PRM", "PRMstar"});
    p.planning_time = param<double>(node, e + "planning_time", 5.0);
    p.goal_position_tolerance = param<double>(node, e + "goal_position_tolerance", 0.001);
    p.goal_orientation_tolerance = param<double>(node, e + "goal_orientation_tolerance", 0.01);

    p.run_compute_cartesian_path = param<bool>(node, e + "run_compute_cartesian_path", true);
    p.cartesian_eef_step = param<double>(node, e + "cartesian_eef_step", 0.01);
    p.cartesian_jump_threshold = param<double>(node, e + "cartesian_jump_threshold", 0.0);
    p.run_pilz_lin = param<bool>(node, e + "run_pilz_lin", true);
    p.pilz_pipeline_id = param<std::string>(node, e + "pilz_pipeline_id", "pilz_industrial_motion_planner");
    p.pilz_velocity_scaling = param<double>(node, e + "pilz_velocity_scaling", 0.1);
    p.pilz_acceleration_scaling = param<double>(node, e + "pilz_acceleration_scaling", 0.1);

    p.approach_gamma = param<double>(node, e + "approach_gamma", 1.0);
    p.gamma_sweep = param<std::vector<double>>(node, e + "gamma_sweep", {0.001, 0.01, 0.1, 1.0, 10.0, 100.0, 1000.0});
    p.approach_trajectory_density = param<int>(node, e + "approach_trajectory_density", 10);
    p.post_grasp_trajectory_density = param<int>(node, e + "post_grasp_trajectory_density", 10);
    p.post_grasp_vir_screw_order = param<std::string>(node, e + "post_grasp_vir_screw_order", "NONE");
    p.cca_accuracy = param<double>(node, e + "cca_accuracy", 0.1);
    p.cca_closure_err_threshold_ang = param<double>(node, e + "cca_closure_err_threshold_ang", 1e-4);
    p.cca_closure_err_threshold_lin = param<double>(node, e + "cca_closure_err_threshold_lin", 1e-5);
    p.lc_ik_max_itr = param<int>(node, e + "lc_ik_max_itr", 200);
    p.projection_ik_max_itr = param<int>(node, e + "projection_ik_max_itr", 10000);
    p.projection_update_method = param<std::string>(node, e + "projection_update_method", "BEST");

    p.validation_max_joint_step = param<double>(node, e + "validation_max_joint_step", 0.05);
    p.metric_max_joint_step = param<double>(node, e + "metric_max_joint_step", 0.01);

    p.num_starts = param<int>(node, e + "num_starts", 5);
    p.pose_goals_per_start = param<int>(node, e + "pose_goals_per_start", 30);
    p.tasks_per_start = param<int>(node, e + "tasks_per_start", 30);
    p.use_fixed_starts = param<bool>(node, e + "use_fixed_starts", false);
    p.start_configs_flat = param<std::vector<double>>(node, e + "start_configs_flat", {});
    p.box_min = param<std::vector<double>>(node, e + "box_min", {-0.3, -0.3, -0.3});
    p.box_max = param<std::vector<double>>(node, e + "box_max", {0.3, 0.3, 0.3});
    p.rpy_min = param<std::vector<double>>(node, e + "rpy_min", {-M_PI / 4.0, -M_PI / 4.0, -M_PI / 4.0});
    p.rpy_max = param<std::vector<double>>(node, e + "rpy_max", {M_PI / 4.0, M_PI / 4.0, M_PI / 4.0});
    p.ik_timeout = param<double>(node, e + "ik_timeout", 0.05);
    p.ik_solutions_per_grasp = param<int>(node, e + "ik_solutions_per_grasp", 8);
    p.ik_distinct_threshold = param<double>(node, e + "ik_distinct_threshold", 0.2);
    p.max_samples_per_query = param<int>(node, e + "max_samples_per_query", 200);
    p.affordance_tries_per_grasp = param<int>(node, e + "affordance_tries_per_grasp", 5);
    p.aff_location_min = param<double>(node, e + "aff_location_min", 0.05);
    p.aff_location_max = param<double>(node, e + "aff_location_max", 0.25);
    p.aff_rotation_min = param<double>(node, e + "aff_rotation_min", 0.5);
    p.aff_rotation_max = param<double>(node, e + "aff_rotation_max", 1.5);
    p.aff_translation_min = param<double>(node, e + "aff_translation_min", 0.05);
    p.aff_translation_max = param<double>(node, e + "aff_translation_max", 0.25);
    p.aff_pitch_min = param<double>(node, e + "aff_pitch_min", 0.02);
    p.aff_pitch_max = param<double>(node, e + "aff_pitch_max", 0.1);
    p.aff_types = param<std::vector<std::string>>(node, e + "aff_types", {"rotation", "translation", "screw"});
    return p;
}

///------------------------------------------------------------------------------------------------------------------///
/// Small helpers
///------------------------------------------------------------------------------------------------------------------///

double secondsSince(const Clock::time_point &t0)
{
    return std::chrono::duration<double>(Clock::now() - t0).count();
}

affordance_util::VirtualScrewOrder virScrewOrderFromString(const std::string &s)
{
    static const std::map<std::string, affordance_util::VirtualScrewOrder> m = {
        {"XYZ", affordance_util::VirtualScrewOrder::XYZ}, {"YZX", affordance_util::VirtualScrewOrder::YZX},
        {"ZXY", affordance_util::VirtualScrewOrder::ZXY}, {"XY", affordance_util::VirtualScrewOrder::XY},
        {"YZ", affordance_util::VirtualScrewOrder::YZ},   {"ZX", affordance_util::VirtualScrewOrder::ZX},
        {"NONE", affordance_util::VirtualScrewOrder::NONE}};
    const auto it = m.find(s);
    if (it == m.end())
        throw std::invalid_argument("Unknown vir_screw_order: " + s);
    return it->second;
}

cc_affordance_planner::UpdateMethod updateMethodFromString(const std::string &s)
{
    if (s == "INVERSE")
        return cc_affordance_planner::UpdateMethod::INVERSE;
    if (s == "TRANSPOSE")
        return cc_affordance_planner::UpdateMethod::TRANSPOSE;
    if (s == "BEST")
        return cc_affordance_planner::UpdateMethod::BEST;
    throw std::invalid_argument("Unknown update method: " + s);
}

affordance_util::ScrewType screwTypeFromString(const std::string &s)
{
    if (s == "rotation")
        return affordance_util::ScrewType::ROTATION;
    if (s == "translation")
        return affordance_util::ScrewType::TRANSLATION;
    if (s == "screw")
        return affordance_util::ScrewType::SCREW;
    throw std::invalid_argument("Unknown affordance type: " + s);
}

std::string jointsToString(const Eigen::VectorXd &q)
{
    std::ostringstream oss;
    oss << std::setprecision(8);
    for (Eigen::Index i = 0; i < q.size(); ++i)
        oss << (i ? ";" : "") << q(i);
    return oss.str();
}

std::vector<double> toStd(const Eigen::VectorXd &v)
{
    return std::vector<double>(v.data(), v.data() + v.size());
}

Eigen::VectorXd toEigen(const std::vector<double> &v)
{
    return Eigen::Map<const Eigen::VectorXd>(v.data(), static_cast<Eigen::Index>(v.size()));
}

std::vector<double> isoToVec(const Eigen::Isometry3d &T) // [x, y, z, qx, qy, qz, qw]
{
    const Eigen::Quaterniond q(T.rotation());
    return {T.translation().x(), T.translation().y(), T.translation().z(), q.x(), q.y(), q.z(), q.w()};
}

Eigen::Isometry3d vecToIso(const std::vector<double> &v)
{
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(v.at(0), v.at(1), v.at(2));
    T.linear() = Eigen::Quaterniond(v.at(6), v.at(3), v.at(4), v.at(5)).normalized().toRotationMatrix();
    return T;
}

// Resample a joint path linearly so that no joint moves more than max_step between consecutive points
std::vector<Eigen::VectorXd> resample(const std::vector<Eigen::VectorXd> &path, double max_step)
{
    if (path.size() < 2)
        return path;
    std::vector<Eigen::VectorXd> out{path.front()};
    for (size_t i = 1; i < path.size(); ++i)
    {
        const Eigen::VectorXd d = path[i] - path[i - 1];
        const int n = std::max(1, static_cast<int>(std::ceil(d.cwiseAbs().maxCoeff() / max_step)));
        for (int k = 1; k <= n; ++k)
            out.push_back(path[i - 1] + d * (static_cast<double>(k) / n));
    }
    return out;
}

///------------------------------------------------------------------------------------------------------------------///
/// Robot: joint-order mapping between MoveIt and CCA, FK, validation and metrics
///------------------------------------------------------------------------------------------------------------------///

enum class Failure
{
    NONE,
    PLAN_FAILED,       // MoveIt planner returned no plan
    PATH_INCOMPLETE,   // computeCartesianPath achieved less than the full path
    IK_NONCONVERGENCE, // CCA trajectory PARTIAL or UNSET (iteration budget reached)
    PLANNER_EXCEPTION, // CCA threw invalid_argument
    JOINT_LIMIT,
    SELF_COLLISION,
    NOT_ATTEMPTED // e.g. post-grasp when the approach failed
};

std::string toString(Failure f)
{
    switch (f)
    {
    case Failure::NONE:
        return "";
    case Failure::PLAN_FAILED:
        return "plan_failed";
    case Failure::PATH_INCOMPLETE:
        return "path_incomplete";
    case Failure::IK_NONCONVERGENCE:
        return "ik_nonconvergence";
    case Failure::PLANNER_EXCEPTION:
        return "planner_exception";
    case Failure::JOINT_LIMIT:
        return "joint_limit";
    case Failure::SELF_COLLISION:
        return "self_collision";
    case Failure::NOT_ATTEMPTED:
        return "not_attempted";
    }
    return "unknown";
}

struct PhaseResult
{
    bool success = false;
    Failure failure = Failure::NOT_ATTEMPTED;
    double time_s = std::nan("");      // planner call plus the shared joint-limit and collision validation
    double plan_time_s = std::nan(""); // planner call only
    std::vector<Eigen::VectorXd> path; // MoveIt joint order
    Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
    bool has_target = false;
};

struct Metrics
{
    size_t n_points = 0;
    double joint_dist = std::nan("");
    double ee_pos_dist = std::nan("");
    double ee_rot_dist = std::nan("");
    double max_joint_step = std::nan("");
    double final_pos_err = std::nan("");
    double final_rot_err = std::nan("");
};

class Robot
{
  public:
    Robot(const MoveGroup &move_group, const affordance_util::RobotConfig &cca_config, const Params &p,
          const moveit::core::RobotState &template_state)
        : model_(move_group.getRobotModel()), jmg_(model_->getJointModelGroup(p.planning_group)),
          cca_(cca_config), base_frame_(p.base_frame.empty() ? cca_config.frame_names.ref : p.base_frame),
          ee_link_(p.ee_link.empty() ? cca_config.frame_names.tool : p.ee_link),
          scene_(std::make_shared<planning_scene::PlanningScene>(model_)),
          state_(template_state)
    {
        if (!jmg_)
            throw std::runtime_error("MoveIt planning group not found: " + p.planning_group);

        // Map CCA joint order <-> MoveIt group variable order by joint name
        const std::vector<std::string> &moveit_names = jmg_->getVariableNames();
        const std::vector<std::string> &cca_names = cca_.joint_names.robot;
        if (moveit_names.size() != cca_names.size())
            throw std::runtime_error("MoveIt group and CCA robot have different numbers of joints");
        for (const auto &name : cca_names)
        {
            const auto it = std::find(moveit_names.begin(), moveit_names.end(), name);
            if (it == moveit_names.end())
                throw std::runtime_error("CCA joint '" + name + "' is not in MoveIt group " + p.planning_group);
            cca_to_moveit_.push_back(static_cast<int>(std::distance(moveit_names.begin(), it)));
        }
        state_.update();
    }

    size_t dof() const
    {
        return cca_to_moveit_.size();
    }
    const moveit::core::JointModelGroup *jmg() const
    {
        return jmg_;
    }
    const std::string &baseFrame() const
    {
        return base_frame_;
    }
    const std::string &eeLink() const
    {
        return ee_link_;
    }
    const affordance_util::RobotConfig &cca() const
    {
        return cca_;
    }
    const std::vector<std::string> &moveitJointNames() const
    {
        return jmg_->getVariableNames();
    }

    Eigen::VectorXd toCca(const Eigen::VectorXd &q_moveit) const
    {
        Eigen::VectorXd q(dof());
        for (size_t i = 0; i < dof(); ++i)
            q(static_cast<Eigen::Index>(i)) = q_moveit(cca_to_moveit_[i]);
        return q;
    }

    Eigen::VectorXd toMoveit(const Eigen::VectorXd &q_cca) const
    {
        Eigen::VectorXd q(dof());
        for (size_t i = 0; i < dof(); ++i)
            q(cca_to_moveit_[i]) = q_cca(static_cast<Eigen::Index>(i));
        return q;
    }

    // Full robot state with the group set to q (other joints keep the template values)
    moveit::core::RobotState stateAt(const Eigen::VectorXd &q_moveit) const
    {
        moveit::core::RobotState s(state_);
        s.setJointGroupPositions(jmg_, q_moveit);
        s.update();
        return s;
    }

    // EE pose in the base frame from MoveIt FK
    Eigen::Isometry3d fk(const Eigen::VectorXd &q_moveit) const
    {
        const moveit::core::RobotState s = stateAt(q_moveit);
        return s.getGlobalLinkTransform(base_frame_).inverse() * s.getGlobalLinkTransform(ee_link_);
    }

    // Transform from the model (planning) frame to the base frame; fixed because only the group moves
    Eigen::Isometry3d modelToBase() const
    {
        return state_.getGlobalLinkTransform(base_frame_);
    }

    // Check that MoveIt's FK for ee_link in base_frame matches CCA's FK; otherwise poses would be inconsistent
    void checkFkConsistency(std::mt19937 &rng) const
    {
        for (int k = 0; k < 5; ++k)
        {
            const Eigen::VectorXd q = randomConfig(rng);
            const Eigen::Isometry3d T_moveit = fk(q);
            const Eigen::Matrix4d T_cca = affordance_util::FKinSpace(cca_.M, cca_.Slist, toCca(q));
            const double dp = (T_moveit.translation() - T_cca.block<3, 1>(0, 3)).norm();
            const double dr =
                Eigen::AngleAxisd(T_moveit.rotation().transpose() * T_cca.block<3, 3>(0, 0)).angle();
            if (dp > 1e-4 || dr > 1e-3)
            {
                std::ostringstream oss;
                oss << "MoveIt FK (" << base_frame_ << " -> " << ee_link_
                    << ") does not match the CCA screw model (position error " << dp << " m, rotation error " << dr
                    << " rad). Set exp.base_frame and exp.ee_link to the CCA reference and tool frames.";
                throw std::runtime_error(oss.str());
            }
        }
    }

    Eigen::VectorXd randomConfig(std::mt19937 &rng) const
    {
        Eigen::VectorXd q(dof());
        const auto &bounds = jmg_->getActiveJointModelsBounds();
        size_t idx = 0;
        for (const auto *jb : bounds)
        {
            for (const auto &b : *jb)
            {
                const double lo = b.position_bounded_ ? b.min_position_ : -M_PI;
                const double hi = b.position_bounded_ ? b.max_position_ : M_PI;
                q(static_cast<Eigen::Index>(idx++)) = std::uniform_real_distribution<double>(lo, hi)(rng);
            }
        }
        return q;
    }

    // Returns NONE if every state of the resampled path is within limits and collision-free
    Failure validate(const std::vector<Eigen::VectorXd> &path, double max_step) const
    {
        for (const auto &q : resample(path, max_step))
        {
            moveit::core::RobotState s = stateAt(q);
            if (!s.satisfiesBounds(jmg_))
                return Failure::JOINT_LIMIT;
            collision_detection::CollisionRequest req; // whole robot, allowed pairs from the SRDF
            collision_detection::CollisionResult res;
            scene_->checkCollision(req, res, s);
            if (res.collision)
                return Failure::SELF_COLLISION;
        }
        return Failure::NONE;
    }

    Metrics metrics(const PhaseResult &r, double metric_step) const
    {
        Metrics m;
        if (!r.success || r.path.size() < 2)
            return m;
        m.n_points = r.path.size();
        m.joint_dist = 0.0;
        m.max_joint_step = 0.0;
        for (size_t i = 1; i < r.path.size(); ++i)
        {
            const Eigen::VectorXd d = r.path[i] - r.path[i - 1];
            m.joint_dist += d.norm();
            m.max_joint_step = std::max(m.max_joint_step, d.cwiseAbs().maxCoeff());
        }
        m.ee_pos_dist = 0.0;
        m.ee_rot_dist = 0.0;
        const auto dense = resample(r.path, metric_step);
        Eigen::Isometry3d prev = fk(dense.front());
        for (size_t i = 1; i < dense.size(); ++i)
        {
            const Eigen::Isometry3d curr = fk(dense[i]);
            m.ee_pos_dist += (curr.translation() - prev.translation()).norm();
            m.ee_rot_dist += std::abs(Eigen::AngleAxisd(prev.rotation().transpose() * curr.rotation()).angle());
            prev = curr;
        }
        if (r.has_target)
        {
            const Eigen::Isometry3d err = r.target.inverse() * fk(r.path.back());
            m.final_pos_err = err.translation().norm();
            m.final_rot_err = std::abs(Eigen::AngleAxisd(err.rotation()).angle());
        }
        return m;
    }

    // Up to `count` distinct, valid IK solutions for a base-frame pose
    std::vector<Eigen::VectorXd> ikSolutions(const Eigen::Isometry3d &T_base_pose, int count, double timeout,
                                             double distinct, std::mt19937 &rng, int attempts_scale = 4) const
    {
        std::vector<Eigen::VectorXd> sols;
        const Eigen::Isometry3d T_model_pose = modelToBase() * T_base_pose;
        random_numbers::RandomNumberGenerator mrng(static_cast<uint32_t>(rng()));
        for (int a = 0; a < count * attempts_scale && static_cast<int>(sols.size()) < count; ++a)
        {
            moveit::core::RobotState s(state_);
            s.setToRandomPositions(jmg_, mrng);
            if (!s.setFromIK(jmg_, T_model_pose, ee_link_, timeout))
                continue;
            Eigen::VectorXd q;
            s.copyJointGroupPositions(jmg_, q);
            if (validate({q}, 1.0) != Failure::NONE)
                continue;
            const bool is_new = std::none_of(sols.begin(), sols.end(), [&](const Eigen::VectorXd &o) {
                return (o - q).cwiseAbs().maxCoeff() < distinct;
            });
            if (is_new)
                sols.push_back(q);
        }
        return sols;
    }

  private:
    moveit::core::RobotModelConstPtr model_;
    const moveit::core::JointModelGroup *jmg_;
    affordance_util::RobotConfig cca_;
    std::string base_frame_;
    std::string ee_link_;
    std::shared_ptr<planning_scene::PlanningScene> scene_; // empty world: self-collision only
    moveit::core::RobotState state_;
    std::vector<int> cca_to_moveit_;
};

///------------------------------------------------------------------------------------------------------------------///
/// Queries
///------------------------------------------------------------------------------------------------------------------///

struct Affordance
{
    std::string type;
    Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d location = Eigen::Vector3d::Zero();
    double pitch = 0.0;
    double goal = 0.0; // post-grasp displacement (rad or m)
};

struct PoseGoal
{
    Eigen::Isometry3d pose; // base frame
};

struct Task
{
    Eigen::Isometry3d grasp; // affordative grasp pose, base frame (theta_grasp = 0)
    Affordance aff;
    int n_ik_solutions = 0;     // distinct valid IK solutions found at the grasp
    int n_feasible_lc = 0;      // of those, post-grasp succeeds with LC-IK
    int n_feasible_proj = 0;    // of those, post-grasp succeeds with projection
};

struct StartQueries
{
    Eigen::VectorXd q_start; // MoveIt order
    std::vector<PoseGoal> pose_goals;
    std::vector<Task> tasks;
};

struct QuerySet
{
    std::string robot_name;
    std::string base_frame;
    std::string ee_link;
    std::vector<std::string> joint_names;
    int seed = 0;
    std::vector<StartQueries> starts;
};

affordance_util::ScrewInfo toScrewInfo(const Affordance &a)
{
    affordance_util::ScrewInfo si;
    si.type = screwTypeFromString(a.type);
    si.axis = a.axis.normalized();
    si.location = a.location;
    if (si.type == affordance_util::ScrewType::SCREW)
        si.pitch = a.pitch;
    return si;
}

// Pose reached after moving `pose` along the affordance screw by `theta` (space-frame screw)
Eigen::Isometry3d moveAlongScrew(const Affordance &a, const Eigen::Isometry3d &pose, double theta)
{
    const Eigen::Matrix<double, 6, 1> S = affordance_util::get_screw(toScrewInfo(a));
    const Eigen::Matrix4d T = affordance_util::MatrixExp6(affordance_util::VecTose3(S * theta)) * pose.matrix();
    Eigen::Isometry3d out;
    out.matrix() = T;
    return out;
}

void writeQueries(const QuerySet &qs, const std::string &file)
{
    YAML::Emitter out;
    out << YAML::BeginMap;
    out << YAML::Key << "robot_name" << YAML::Value << qs.robot_name;
    out << YAML::Key << "base_frame" << YAML::Value << qs.base_frame;
    out << YAML::Key << "ee_link" << YAML::Value << qs.ee_link;
    out << YAML::Key << "seed" << YAML::Value << qs.seed;
    out << YAML::Key << "joint_names" << YAML::Value << YAML::Flow << qs.joint_names;
    out << YAML::Key << "starts" << YAML::Value << YAML::BeginSeq;
    for (const auto &s : qs.starts)
    {
        out << YAML::BeginMap;
        out << YAML::Key << "q_start" << YAML::Value << YAML::Flow << toStd(s.q_start);
        out << YAML::Key << "pose_goals" << YAML::Value << YAML::BeginSeq;
        for (const auto &g : s.pose_goals)
            out << YAML::Flow << isoToVec(g.pose);
        out << YAML::EndSeq;
        out << YAML::Key << "tasks" << YAML::Value << YAML::BeginSeq;
        for (const auto &t : s.tasks)
        {
            out << YAML::BeginMap;
            out << YAML::Key << "grasp" << YAML::Value << YAML::Flow << isoToVec(t.grasp);
            out << YAML::Key << "type" << YAML::Value << t.aff.type;
            out << YAML::Key << "axis" << YAML::Value << YAML::Flow
                << std::vector<double>{t.aff.axis.x(), t.aff.axis.y(), t.aff.axis.z()};
            out << YAML::Key << "location" << YAML::Value << YAML::Flow
                << std::vector<double>{t.aff.location.x(), t.aff.location.y(), t.aff.location.z()};
            out << YAML::Key << "pitch" << YAML::Value << t.aff.pitch;
            out << YAML::Key << "goal" << YAML::Value << t.aff.goal;
            out << YAML::Key << "n_ik_solutions" << YAML::Value << t.n_ik_solutions;
            out << YAML::Key << "n_feasible_lc" << YAML::Value << t.n_feasible_lc;
            out << YAML::Key << "n_feasible_proj" << YAML::Value << t.n_feasible_proj;
            out << YAML::EndMap;
        }
        out << YAML::EndSeq;
        out << YAML::EndMap;
    }
    out << YAML::EndSeq;
    out << YAML::EndMap;

    const auto dir = std::filesystem::path(file).parent_path();
    if (!dir.empty())
        std::filesystem::create_directories(dir);
    std::ofstream f(file);
    f << out.c_str() << "\n";
}

QuerySet readQueries(const std::string &file)
{
    const YAML::Node root = YAML::LoadFile(file);
    QuerySet qs;
    qs.robot_name = root["robot_name"].as<std::string>();
    qs.base_frame = root["base_frame"].as<std::string>();
    qs.ee_link = root["ee_link"].as<std::string>();
    qs.seed = root["seed"].as<int>();
    qs.joint_names = root["joint_names"].as<std::vector<std::string>>();
    for (const auto &sn : root["starts"])
    {
        StartQueries s;
        s.q_start = toEigen(sn["q_start"].as<std::vector<double>>());
        for (const auto &gn : sn["pose_goals"])
            s.pose_goals.push_back({vecToIso(gn.as<std::vector<double>>())});
        for (const auto &tn : sn["tasks"])
        {
            Task t;
            t.grasp = vecToIso(tn["grasp"].as<std::vector<double>>());
            t.aff.type = tn["type"].as<std::string>();
            t.aff.axis = toEigen(tn["axis"].as<std::vector<double>>());
            t.aff.location = toEigen(tn["location"].as<std::vector<double>>());
            t.aff.pitch = tn["pitch"].as<double>();
            t.aff.goal = tn["goal"].as<double>();
            t.n_ik_solutions = tn["n_ik_solutions"].as<int>();
            t.n_feasible_lc = tn["n_feasible_lc"].as<int>();
            t.n_feasible_proj = tn["n_feasible_proj"].as<int>();
            s.tasks.push_back(t);
        }
        qs.starts.push_back(s);
    }
    return qs;
}

///------------------------------------------------------------------------------------------------------------------///
/// Planners
///------------------------------------------------------------------------------------------------------------------///

class Planners
{
  public:
    Planners(const Params &p, const Robot &robot, std::shared_ptr<MoveGroup> mg) : p_(p), robot_(robot), mg_(mg)
    {
    }

    cc_affordance_planner::PlannerConfig ccaConfig(cc_affordance_planner::IkFormulation formulation) const
    {
        cc_affordance_planner::PlannerConfig c;
        c.accuracy = p_.cca_accuracy;
        c.closure_err_threshold_ang = p_.cca_closure_err_threshold_ang;
        c.closure_err_threshold_lin = p_.cca_closure_err_threshold_lin;
        c.ik_formulation = formulation;
        if (formulation == cc_affordance_planner::IkFormulation::LOOP_CLOSURE)
        {
            c.ik_max_itr = p_.lc_ik_max_itr;
            c.update_method = cc_affordance_planner::UpdateMethod::INVERSE;
        }
        else
        {
            c.ik_max_itr = p_.projection_ik_max_itr;
            c.update_method = updateMethodFromString(p_.projection_update_method);
        }
        return c;
    }

    // Runs one CCA task from q_start (MoveIt order), validates, and fills a PhaseResult (path in MoveIt order,
    // starting with q_start). time_s covers planning and validation, plan_time_s planning only.
    PhaseResult runCca(const Eigen::VectorXd &q_start, const cc_affordance_planner::TaskDescription &td,
                       const cc_affordance_planner::PlannerConfig &cfg) const
    {
        PhaseResult r;
        const auto t0 = Clock::now();
        affordance_util::RobotDescription rd;
        rd.slist = robot_.cca().Slist;
        rd.M = robot_.cca().M;
        rd.joint_states = robot_.toCca(q_start);

        cc_affordance_planner::PlannerResult res;
        try
        {
            cc_affordance_planner::CcAffordancePlannerInterface planner(cfg);
            res = planner.generate_joint_trajectory(rd, td);
        }
        catch (const std::invalid_argument &)
        {
            r.failure = Failure::PLANNER_EXCEPTION;
            r.time_s = r.plan_time_s = secondsSince(t0);
            return r;
        }
        r.plan_time_s = secondsSince(t0);

        if (!res.success || res.trajectory_description != cc_affordance_planner::TrajectoryDescription::FULL)
        {
            r.failure = Failure::IK_NONCONVERGENCE;
            r.time_s = r.plan_time_s;
            return r;
        }
        r.path.reserve(res.joint_trajectory.size() + 1);
        r.path.push_back(q_start);
        for (const auto &pt : res.joint_trajectory)
        {
            const Eigen::VectorXd q = robot_.toMoveit(pt.head(static_cast<Eigen::Index>(robot_.dof())));
            if ((q - r.path.back()).cwiseAbs().maxCoeff() > 1e-12) // the library's first point is the start
                r.path.push_back(q);
        }
        r.failure = robot_.validate(r.path, p_.validation_max_joint_step);
        r.success = r.failure == Failure::NONE;
        r.time_s = secondsSince(t0);
        return r;
    }

    // CCA-Approach to a pose goal (E1/E3): CARTESIAN_GOAL is the library's pose-goal special case of approach
    PhaseResult ccaPoseGoal(const Eigen::VectorXd &q_start, const Eigen::Isometry3d &goal, double gamma) const
    {
        cc_affordance_planner::TaskDescription td(cc_affordance_planner::PlanningType::CARTESIAN_GOAL);
        td.goal.canonical_pose = goal.matrix();
        td.trajectory_density = p_.approach_trajectory_density;
        td.approach_gamma = gamma;
        PhaseResult r = runCca(q_start, td, ccaConfig(cc_affordance_planner::IkFormulation::LOOP_CLOSURE));
        r.target = goal;
        r.has_target = true;
        return r;
    }

    // Unified approach phase (E2): approach the affordative grasp pose in the closed-chain model, theta_grasp = 0
    PhaseResult ccaApproach(const Eigen::VectorXd &q_start, const Task &task) const
    {
        cc_affordance_planner::TaskDescription td(cc_affordance_planner::PlanningType::APPROACH);
        td.affordance_info = toScrewInfo(task.aff);
        td.goal.canonical_pose = task.grasp.matrix();
        td.goal.affordance = 0.0;
        td.trajectory_density = p_.approach_trajectory_density;
        td.approach_gamma = p_.approach_gamma;
        PhaseResult r = runCca(q_start, td, ccaConfig(cc_affordance_planner::IkFormulation::LOOP_CLOSURE));
        r.target = task.grasp;
        r.has_target = true;
        return r;
    }

    // Post-grasp affordance motion from q_grasp with the chosen IK formulation
    PhaseResult ccaPostGrasp(const Eigen::VectorXd &q_grasp, const Task &task,
                             cc_affordance_planner::IkFormulation formulation) const
    {
        cc_affordance_planner::TaskDescription td(cc_affordance_planner::PlanningType::AFFORDANCE);
        td.motion_type = cc_affordance_planner::MotionType::AFFORDANCE;
        td.vir_screw_order = virScrewOrderFromString(p_.post_grasp_vir_screw_order);
        td.affordance_info = toScrewInfo(task.aff);
        td.goal.affordance = task.aff.goal;
        td.trajectory_density = p_.post_grasp_trajectory_density;
        PhaseResult r = runCca(q_grasp, td, ccaConfig(formulation));
        r.target = moveAlongScrew(task.aff, robot_.fk(q_grasp), task.aff.goal);
        r.has_target = true;
        return r;
    }

    // MoveIt OMPL pose goal
    PhaseResult ompl(const Eigen::VectorXd &q_start, const Eigen::Isometry3d &goal, const std::string &planner_id)
    {
        prepare(q_start, "ompl", planner_id);
        mg_->setPoseTarget(tf2::toMsg(goal));
        return planAndConvert(goal);
    }

    // Pilz LIN pose goal
    PhaseResult pilzLin(const Eigen::VectorXd &q_start, const Eigen::Isometry3d &goal)
    {
        prepare(q_start, p_.pilz_pipeline_id, "LIN");
        mg_->setMaxVelocityScalingFactor(p_.pilz_velocity_scaling);
        mg_->setMaxAccelerationScalingFactor(p_.pilz_acceleration_scaling);
        mg_->setPoseTarget(tf2::toMsg(goal));
        PhaseResult r = planAndConvert(goal);
        mg_->setMaxVelocityScalingFactor(1.0);
        mg_->setMaxAccelerationScalingFactor(1.0);
        return r;
    }

    // computeCartesianPath to a single pose goal; success only if the whole straight-line path is achieved
    PhaseResult cartesianPath(const Eigen::VectorXd &q_start, const Eigen::Isometry3d &goal)
    {
        PhaseResult r;
        r.target = goal;
        r.has_target = true;
        mg_->clearPoseTargets();
        mg_->setStartState(robot_.stateAt(q_start));
        moveit_msgs::msg::RobotTrajectory traj;
        const auto t0 = Clock::now();
        const double fraction = mg_->computeCartesianPath({tf2::toMsg(goal)}, p_.cartesian_eef_step,
                                                          p_.cartesian_jump_threshold, traj, true);
        r.plan_time_s = secondsSince(t0);
        if (fraction < 1.0 - 1e-9)
        {
            r.failure = Failure::PATH_INCOMPLETE;
            r.time_s = r.plan_time_s;
            return r;
        }
        r.path = convert(traj.joint_trajectory, q_start);
        r.failure = robot_.validate(r.path, p_.validation_max_joint_step);
        r.success = r.failure == Failure::NONE;
        r.time_s = secondsSince(t0);
        return r;
    }

  private:
    const Params &p_;
    const Robot &robot_;
    std::shared_ptr<MoveGroup> mg_;

    void prepare(const Eigen::VectorXd &q_start, const std::string &pipeline, const std::string &planner_id)
    {
        mg_->clearPoseTargets();
        mg_->setPlanningPipelineId(pipeline);
        mg_->setPlannerId(planner_id);
        mg_->setStartState(robot_.stateAt(q_start));
    }

    PhaseResult planAndConvert(const Eigen::Isometry3d &goal)
    {
        PhaseResult r;
        r.target = goal;
        r.has_target = true;
        MoveGroup::Plan plan;
        const auto t0 = Clock::now();
        const bool ok = mg_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
        r.plan_time_s = secondsSince(t0);
        mg_->clearPoseTargets();
        if (!ok)
        {
            r.failure = Failure::PLAN_FAILED;
            r.time_s = r.plan_time_s;
            return r;
        }
        r.path = convert(plan.trajectory_.joint_trajectory, Eigen::VectorXd()); // first point is the start state
        r.failure = robot_.validate(r.path, p_.validation_max_joint_step);
        r.success = r.failure == Failure::NONE;
        r.time_s = secondsSince(t0);
        return r;
    }

    // Joint trajectory message -> MoveIt group order; prepends q_start if given and not already the first point
    std::vector<Eigen::VectorXd> convert(const trajectory_msgs::msg::JointTrajectory &jt,
                                         const Eigen::VectorXd &q_start) const
    {
        const auto &names = robot_.moveitJointNames();
        std::vector<int> idx;
        for (const auto &n : names)
        {
            const auto it = std::find(jt.joint_names.begin(), jt.joint_names.end(), n);
            if (it == jt.joint_names.end())
                throw std::runtime_error("Trajectory is missing joint " + n);
            idx.push_back(static_cast<int>(std::distance(jt.joint_names.begin(), it)));
        }
        std::vector<Eigen::VectorXd> path;
        if (q_start.size() > 0)
            path.push_back(q_start);
        for (const auto &pt : jt.points)
        {
            Eigen::VectorXd q(static_cast<Eigen::Index>(names.size()));
            for (size_t i = 0; i < names.size(); ++i)
                q(static_cast<Eigen::Index>(i)) = pt.positions.at(static_cast<size_t>(idx[i]));
            if (path.empty() || (q - path.back()).cwiseAbs().maxCoeff() > 1e-12)
                path.push_back(q);
        }
        return path;
    }
};

///------------------------------------------------------------------------------------------------------------------///
/// Results writer (long format)
///------------------------------------------------------------------------------------------------------------------///

class ResultsWriter
{
  public:
    ResultsWriter(const Params &p, const std::string &experiment, const Robot &robot)
        : p_(p), experiment_(experiment), robot_(robot)
    {
        std::filesystem::create_directories(p.output_dir);
        const std::string tag = p.results_tag.empty() ? "" : "_" + p.results_tag;
        path_ = p.output_dir + "/" + experiment + "_" + p.robot_name + tag + ".csv";
        f_.open(path_);
        f_ << "experiment,robot,start,query,method,planner,phase,gamma,success,failure,time_s,plan_time_s,n_points,joint_dist,"
              "ee_pos_dist,ee_rot_dist,max_joint_step,final_pos_err,final_rot_err,q_end\n";
        f_ << std::setprecision(10);
    }

    void write(int start, int query, const std::string &method, const std::string &planner, const std::string &phase,
               double gamma, const PhaseResult &r)
    {
        const Metrics m = robot_.metrics(r, p_.metric_max_joint_step);
        f_ << experiment_ << "," << p_.robot_name << "," << start << "," << query << "," << method << "," << planner
           << "," << phase << "," << gamma << "," << (r.success ? 1 : 0) << "," << toString(r.failure) << ","
           << r.time_s << "," << r.plan_time_s << "," << m.n_points << "," << m.joint_dist << "," << m.ee_pos_dist << "," << m.ee_rot_dist
           << "," << m.max_joint_step << "," << m.final_pos_err << "," << m.final_rot_err << ","
           << (r.path.empty() ? "" : jointsToString(r.path.back())) << "\n";
        f_.flush();
    }

    const std::string &path() const
    {
        return path_;
    }

  private:
    const Params &p_;
    std::string experiment_;
    const Robot &robot_;
    std::string path_;
    std::ofstream f_;
};

// Concatenate two phases into one full-sequence result (success needs both; time is the sum)
PhaseResult combine(const PhaseResult &a, const PhaseResult &b)
{
    PhaseResult r;
    r.success = a.success && b.success;
    r.failure = !a.success ? a.failure : b.failure;
    r.time_s = (std::isnan(a.time_s) ? 0.0 : a.time_s) + (std::isnan(b.time_s) ? 0.0 : b.time_s);
    r.plan_time_s =
        (std::isnan(a.plan_time_s) ? 0.0 : a.plan_time_s) + (std::isnan(b.plan_time_s) ? 0.0 : b.plan_time_s);
    if (r.success)
    {
        r.path = a.path;
        r.path.insert(r.path.end(), b.path.begin() + 1, b.path.end());
        r.target = b.target;
        r.has_target = b.has_target;
    }
    return r;
}

///------------------------------------------------------------------------------------------------------------------///
/// Modes
///------------------------------------------------------------------------------------------------------------------///

Eigen::Isometry3d samplePoseNearEe(const Robot &robot, const Eigen::VectorXd &q_start, const Params &p,
                                   std::mt19937 &rng)
{
    auto U = [&](double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng); };
    Eigen::Isometry3d local = Eigen::Isometry3d::Identity();
    local.translation() = Eigen::Vector3d(U(p.box_min[0], p.box_max[0]), U(p.box_min[1], p.box_max[1]),
                                          U(p.box_min[2], p.box_max[2]));
    local.rotate(Eigen::AngleAxisd(U(p.rpy_min[2], p.rpy_max[2]), Eigen::Vector3d::UnitZ()) *
                 Eigen::AngleAxisd(U(p.rpy_min[1], p.rpy_max[1]), Eigen::Vector3d::UnitY()) *
                 Eigen::AngleAxisd(U(p.rpy_min[0], p.rpy_max[0]), Eigen::Vector3d::UnitX()));
    return robot.fk(q_start) * local; // box and angles are relative to the EE frame at the start, as before
}

Eigen::Vector3d randomUnitVector(std::mt19937 &rng)
{
    std::normal_distribution<double> n(0.0, 1.0);
    Eigen::Vector3d v(n(rng), n(rng), n(rng));
    return v.normalized();
}

Affordance sampleAffordance(const Eigen::Isometry3d &grasp, const Params &p, std::mt19937 &rng)
{
    auto U = [&](double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng); };
    Affordance a;
    a.type = p.aff_types.at(std::uniform_int_distribution<size_t>(0, p.aff_types.size() - 1)(rng));
    a.axis = randomUnitVector(rng);
    a.location = grasp.translation() + U(p.aff_location_min, p.aff_location_max) * randomUnitVector(rng);
    a.pitch = a.type == "screw" ? U(p.aff_pitch_min, p.aff_pitch_max) : 0.0;
    const double sign = U(0.0, 1.0) < 0.5 ? -1.0 : 1.0;
    a.goal = sign * (a.type == "translation" ? U(p.aff_translation_min, p.aff_translation_max)
                                             : U(p.aff_rotation_min, p.aff_rotation_max));
    return a;
}

void runSample(const Params &p, const Robot &robot, const Planners &planners, const rclcpp::Logger &log)
{
    std::mt19937 rng(static_cast<uint32_t>(p.seed));
    QuerySet qs;
    qs.robot_name = p.robot_name;
    qs.base_frame = robot.baseFrame();
    qs.ee_link = robot.eeLink();
    qs.joint_names = robot.moveitJointNames();
    qs.seed = p.seed;

    const size_t dof = robot.dof();
    const bool fixed_starts = p.use_fixed_starts;
    if (fixed_starts && p.start_configs_flat.size() != dof * static_cast<size_t>(p.num_starts))
        throw std::runtime_error("start_configs_flat must have num_starts x dof values (MoveIt joint order)");

    for (int si = 0; si < p.num_starts; ++si)
    {
        StartQueries sq;
        if (fixed_starts)
        {
            sq.q_start = toEigen(std::vector<double>(p.start_configs_flat.begin() + si * dof,
                                                     p.start_configs_flat.begin() + (si + 1) * dof));
            if (robot.validate({sq.q_start}, 1.0) != Failure::NONE)
                throw std::runtime_error("Fixed start configuration " + std::to_string(si) + " is invalid");
        }
        else
        {
            do
            {
                sq.q_start = robot.randomConfig(rng);
            } while (robot.validate({sq.q_start}, 1.0) != Failure::NONE);
        }

        // E1/E3 pose goals: IK-valid, collision-free
        int tries = 0;
        while (static_cast<int>(sq.pose_goals.size()) < p.pose_goals_per_start &&
               tries++ < p.pose_goals_per_start * p.max_samples_per_query)
        {
            const Eigen::Isometry3d pose = samplePoseNearEe(robot, sq.q_start, p, rng);
            if (!robot.ikSolutions(pose, 1, p.ik_timeout, p.ik_distinct_threshold, rng).empty())
                sq.pose_goals.push_back({pose});
        }

        // E2 tasks: affordative grasp poses with random post-grasp affordances
        tries = 0;
        while (static_cast<int>(sq.tasks.size()) < p.tasks_per_start &&
               tries++ < p.tasks_per_start * p.max_samples_per_query)
        {
            Task t;
            t.grasp = samplePoseNearEe(robot, sq.q_start, p, rng);
            const auto sols =
                robot.ikSolutions(t.grasp, p.ik_solutions_per_grasp, p.ik_timeout, p.ik_distinct_threshold, rng);
            if (sols.empty())
                continue;
            t.n_ik_solutions = static_cast<int>(sols.size());
            for (int ai = 0; ai < p.affordance_tries_per_grasp; ++ai)
            {
                t.aff = sampleAffordance(t.grasp, p, rng);
                t.n_feasible_lc = 0;
                t.n_feasible_proj = 0;
                for (const auto &q : sols)
                {
                    t.n_feasible_lc +=
                        planners.ccaPostGrasp(q, t, cc_affordance_planner::IkFormulation::LOOP_CLOSURE).success;
                    t.n_feasible_proj +=
                        planners.ccaPostGrasp(q, t, cc_affordance_planner::IkFormulation::PROJECTION).success;
                }
                if (t.n_feasible_lc + t.n_feasible_proj > 0) // affordative: realizable from some IK solution
                    break;
            }
            if (t.n_feasible_lc + t.n_feasible_proj > 0)
                sq.tasks.push_back(t);
        }
        RCLCPP_INFO(log, "Start %d: %zu pose goals, %zu affordative tasks", si, sq.pose_goals.size(),
                    sq.tasks.size());
        qs.starts.push_back(sq);
    }
    writeQueries(qs, p.query_file);
    RCLCPP_INFO(log, "Wrote queries to %s", p.query_file.c_str());
}

void runPoseGoal(const Params &p, const Robot &robot, Planners &planners, const QuerySet &qs, bool gamma_only,
                 const rclcpp::Logger &log)
{
    ResultsWriter w(p, gamma_only ? "gamma" : "pose_goal", robot);
    const std::vector<double> gammas = gamma_only ? p.gamma_sweep : std::vector<double>{p.approach_gamma};
    for (size_t si = 0; si < qs.starts.size(); ++si)
    {
        const auto &s = qs.starts[si];
        for (size_t gi = 0; gi < s.pose_goals.size(); ++gi)
        {
            const auto &goal = s.pose_goals[gi].pose;
            const int sidx = static_cast<int>(si), gidx = static_cast<int>(gi);
            for (double g : gammas)
                w.write(sidx, gidx, "cca_approach", "lc_ik", "approach", g, planners.ccaPoseGoal(s.q_start, goal, g));
            if (!gamma_only)
            {
                for (const auto &id : p.ompl_planner_ids)
                    w.write(sidx, gidx, "moveit", id, "approach", std::nan(""), planners.ompl(s.q_start, goal, id));
                if (p.run_compute_cartesian_path)
                    w.write(sidx, gidx, "moveit_cartesian", "computeCartesianPath", "approach", std::nan(""),
                            planners.cartesianPath(s.q_start, goal));
                if (p.run_pilz_lin)
                    w.write(sidx, gidx, "moveit_cartesian", "pilz_LIN", "approach", std::nan(""),
                            planners.pilzLin(s.q_start, goal));
            }
            RCLCPP_INFO(log, "Start %zu/%zu, goal %zu/%zu done", si + 1, qs.starts.size(), gi + 1,
                        s.pose_goals.size());
        }
    }
    RCLCPP_INFO(log, "Wrote %s", w.path().c_str());
}

void runFullSequence(const Params &p, const Robot &robot, Planners &planners, const QuerySet &qs,
                     const rclcpp::Logger &log)
{
    using cc_affordance_planner::IkFormulation;
    ResultsWriter w(p, "full_sequence", robot);
    const double g = p.approach_gamma;
    for (size_t si = 0; si < qs.starts.size(); ++si)
    {
        const auto &s = qs.starts[si];
        for (size_t ti = 0; ti < s.tasks.size(); ++ti)
        {
            const auto &task = s.tasks[ti];
            const int sidx = static_cast<int>(si), tidx = static_cast<int>(ti);

            // Unified: approach and post-grasp in the closed-chain model, LC-IK throughout
            const PhaseResult ua = planners.ccaApproach(s.q_start, task);
            PhaseResult up;
            if (ua.success)
                up = planners.ccaPostGrasp(ua.path.back(), task, IkFormulation::LOOP_CLOSURE);
            w.write(sidx, tidx, "unified", "lc_ik", "approach", g, ua);
            w.write(sidx, tidx, "unified", "lc_ik", "post_grasp", g, up);
            w.write(sidx, tidx, "unified", "lc_ik", "full", g, combine(ua, up));

            // Decoupled: MoveIt approach, then CCA post-grasp from MoveIt's final configuration.
            // The same MoveIt plan feeds both post-grasp variants.
            for (const auto &id : p.ompl_planner_ids)
            {
                const PhaseResult ma = planners.ompl(s.q_start, task.grasp, id);
                PhaseResult proj, lc;
                if (ma.success)
                {
                    proj = planners.ccaPostGrasp(ma.path.back(), task, IkFormulation::PROJECTION);
                    lc = planners.ccaPostGrasp(ma.path.back(), task, IkFormulation::LOOP_CLOSURE);
                }
                w.write(sidx, tidx, "moveit_cca_projection", id, "approach", std::nan(""), ma);
                w.write(sidx, tidx, "moveit_cca_projection", id, "post_grasp", std::nan(""), proj);
                w.write(sidx, tidx, "moveit_cca_projection", id, "full", std::nan(""), combine(ma, proj));
                w.write(sidx, tidx, "moveit_lc_ik", id, "approach", std::nan(""), ma);
                w.write(sidx, tidx, "moveit_lc_ik", id, "post_grasp", std::nan(""), lc);
                w.write(sidx, tidx, "moveit_lc_ik", id, "full", std::nan(""), combine(ma, lc));
            }
            RCLCPP_INFO(log, "Start %zu/%zu, task %zu/%zu done", si + 1, qs.starts.size(), ti + 1, s.tasks.size());
        }
    }
    RCLCPP_INFO(log, "Wrote %s", w.path().c_str());
}

} // namespace cca_exp

int main(int argc, char **argv)
{
    using namespace cca_exp;
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("cca_exp");
    // MoveIt reads the robot model from these parameters of this node
    for (const char *name : {"robot_description", "robot_description_semantic"})
    {
        if (!node->has_parameter(name))
        {
            node->declare_parameter<std::string>(name, "");
        }
    }
    std::jthread spinner([node]() { rclcpp::spin(node); });
    const auto log = node->get_logger();

    int exit_code = 0;
    try
    {
        const Params p = loadParams(node);

        // Robot screw model from the cca_<robot>_description.yaml parameters
        const auto pg_map = cca_ros::CcaRos::get_planning_group_info_map(node.get());
        const affordance_util::RobotConfig cca_config = pg_map.at(p.cca_planning_group).robot_config;

        // MoveIt
        MoveGroup::Options options(p.planning_group, "robot_description", p.moveit_namespace);
        auto mg = std::make_shared<MoveGroup>(node, options);
        mg->setPlanningTime(p.planning_time);
        mg->setGoalPositionTolerance(p.goal_position_tolerance);
        mg->setGoalOrientationTolerance(p.goal_orientation_tolerance);

        // Template state for joints outside the group (legs, gripper): current state if available, else defaults
        moveit::core::RobotStatePtr current = mg->getCurrentState(5.0);
        moveit::core::RobotState template_state(mg->getRobotModel());
        if (current)
            template_state = *current;
        else
            template_state.setToDefaultValues();

        Robot robot(*mg, cca_config, p, template_state);
        mg->setEndEffectorLink(robot.eeLink());
        mg->setPoseReferenceFrame(robot.baseFrame());
        std::mt19937 check_rng(12345);
        robot.checkFkConsistency(check_rng);

        Planners planners(p, robot, mg);
        RCLCPP_INFO(log, "Mode '%s', robot '%s', base frame '%s', EE link '%s'", p.mode.c_str(),
                    p.robot_name.c_str(), robot.baseFrame().c_str(), robot.eeLink().c_str());

        if (p.mode == "sample")
            runSample(p, robot, planners, log);
        else
        {
            const QuerySet qs = readQueries(p.query_file);
            if (qs.joint_names != robot.moveitJointNames() || qs.base_frame != robot.baseFrame() ||
                qs.ee_link != robot.eeLink())
                throw std::runtime_error("Query file was sampled for a different robot, frames or joint order");
            if (p.mode == "pose_goal")
                runPoseGoal(p, robot, planners, qs, false, log);
            else if (p.mode == "gamma")
                runPoseGoal(p, robot, planners, qs, true, log);
            else if (p.mode == "full_sequence")
                runFullSequence(p, robot, planners, qs, log);
            else
                throw std::invalid_argument("Unknown mode: " + p.mode);
        }
    }
    catch (const std::exception &e)
    {
        RCLCPP_FATAL(log, "%s", e.what());
        exit_code = 1;
    }

    rclcpp::shutdown();
    return exit_code;
}
