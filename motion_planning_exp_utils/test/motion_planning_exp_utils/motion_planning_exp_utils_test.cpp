#include <gtest/gtest.h>
#include "motion_planning_exp_utils/motion_planning_exp_utils.hpp"
#include "motion_planning_exp_utils/query_sampling.hpp"
#include <filesystem>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <Eigen/Geometry>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

using namespace motion_planning_exp_utils;

// ---- Joint trajectory length ----
TEST(MetricsTests, JointTrajectoryLength_Simple)
{
  trajectory_msgs::msg::JointTrajectory traj;
  traj.joint_names = {"j1"};
  trajectory_msgs::msg::JointTrajectoryPoint p1, p2, p3;
  p1.positions = {0.0};
  p2.positions = {1.0};
  p3.positions = {2.0};
  traj.points = {p1, p2, p3};

  EXPECT_NEAR(computeJointTrajectoryLength(traj, traj.joint_names), 2.0, 1e-6);
}

TEST(MetricsTests, JointTrajectoryLength_MultiJoint)
{
  trajectory_msgs::msg::JointTrajectory traj;
  traj.joint_names = {"j1", "j2"};
  trajectory_msgs::msg::JointTrajectoryPoint a, b, c;
  a.positions = {0.0, 0.0};
  b.positions = {1.0, 2.0};
  c.positions = {4.0, 2.0};
  traj.points = {a, b, c};

  const auto expected = std::sqrt(5.0) + std::sqrt(9.0); // Dist from point 1 to 2 plus point 2 to 3
  EXPECT_NEAR(computeJointTrajectoryLength(traj, traj.joint_names), expected, 1e-6);
  EXPECT_DOUBLE_EQ(computeJointTrajectoryLength(traj, {}), 0.0);
}

// ---- Uniform time step ----
TEST(TimingTests, UniformTimeStep)
{
  // The third entry is a secondary joint without a limit
  const std::vector<Eigen::VectorXd> traj = {Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.3, 0.1, 9.0),
                                             Eigen::Vector3d(0.2, -0.4, 0.0)};

  // The second joint moves most for its limit, 0.5 rad at 0.5 rad/s, although backwards
  EXPECT_NEAR(computeUniformTimeStep(traj, Eigen::Vector2d(1.0, 0.5)), 1.0, 1e-9);
  // With a slower first joint, its 0.3 rad step sets the time
  EXPECT_NEAR(computeUniformTimeStep(traj, Eigen::Vector2d(0.1, 0.5)), 3.0, 1e-9);
  // A path that does not move still gets a positive time step
  EXPECT_EQ(computeUniformTimeStep({traj[0], traj[0], traj[0]}, Eigen::Vector2d(1.0, 0.5)), 0.001);
  EXPECT_EQ(computeUniformTimeStep({traj[0]}, Eigen::Vector2d(1.0, 0.5)), 0.001);
}

// ---- Pose error ----
TEST(MetricsTests, FinalPoseError)
{
  geometry_msgs::msg::Pose target, actual;
  target.position.x = 0; target.position.y = 0; target.position.z = 0;
  target.orientation.w = 1;

  actual.position.x = 2; actual.position.y = -0.2; actual.position.z = 0;
  tf2::Quaternion q;
  q.setRPY(0, 0, M_PI/2);
  actual.orientation = tf2::toMsg(q);

  double pos_err = std::sqrt(2.0*2.0 + (-0.2)*(-0.2));
  CartesianPoseError err = computePoseError(target, actual);
  EXPECT_NEAR(err.position, pos_err, 1e-6);
  EXPECT_NEAR(err.orientation, M_PI/2, 1e-6);
}

// ---- Resampling and validation ----
// One joint about z (limits -4 to 4) that swings a box on a 1 m arm past a post at 90 deg
class TrajectoryTests : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const std::string box = "<collision><geometry><box size='0.1 0.1 0.1'/></geometry></collision>";
    const std::string urdf_xml =
        "<robot name='r'><link name='base'/>"
        "<link name='post'>" + box + "</link><link name='tip'>" + box + "</link>"
        "<joint name='fixed' type='fixed'><parent link='base'/><child link='post'/><origin xyz='0 1 0'/></joint>"
        "<joint name='j1' type='revolute'><parent link='base'/><child link='arm'/><axis xyz='0 0 1'/>"
        "<limit lower='-4' upper='4' effort='1' velocity='1'/></joint><link name='arm'/>"
        "<joint name='tip_joint' type='fixed'><parent link='arm'/><child link='tip'/><origin xyz='1 0 0'/></joint>"
        "</robot>";
    const auto urdf_model = urdf::parseURDF(urdf_xml);
    ASSERT_TRUE(urdf_model);
    auto srdf_model = std::make_shared<srdf::Model>();
    ASSERT_TRUE(srdf_model->initString(*urdf_model, "<robot name='r'><group name='g'><joint name='j1'/></group></robot>"));
    model_ = std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
    scene_ = std::make_shared<planning_scene::PlanningScene>(model_);
  }

  robot_trajectory::RobotTrajectory makeTrajectory(const std::vector<double> &positions)
  {
    robot_trajectory::RobotTrajectory rt(model_, "g");
    for (double q : positions)
    {
      moveit::core::RobotState state(model_);
      state.setToDefaultValues();
      state.setJointGroupPositions("g", std::vector<double>{q});
      state.update();
      rt.addSuffixWayPoint(state, 0.0);
    }
    return rt;
  }

  moveit::core::RobotModelPtr model_;
  planning_scene::PlanningScenePtr scene_;
};

TEST_F(TrajectoryTests, InterpolateTrajectory)
{
  const auto path = interpolateTrajectory(makeTrajectory({0.0, 0.25, 0.25}), 0.1);
  ASSERT_EQ(path.getWayPointCount(), 5u); // 0, 0.25/3, 0.5/3, 0.25, 0.25
  EXPECT_NEAR(path.getWayPoint(1).getVariablePosition("j1"), 0.25 / 3.0, 1e-9);
  EXPECT_NEAR(path.getWayPoint(3).getVariablePosition("j1"), 0.25, 1e-9);
}

TEST_F(TrajectoryTests, CartesianLengthAlongInterpolatedPath)
{
  const auto rt = makeTrajectory({0.0, M_PI / 2.0});
  EXPECT_NEAR(computeCartesianPathLength(rt, "tip").position, std::sqrt(2.0), 1e-6); // Chord between waypoints
  const auto length = computeCartesianPathLength(interpolateTrajectory(rt, 0.01), "tip"); // Arc of radius 1
  EXPECT_NEAR(length.position, M_PI / 2.0, 1e-4);
  EXPECT_NEAR(length.orientation, M_PI / 2.0, 1e-6);
}

TEST_F(TrajectoryTests, StepsBetweenWaypoints)
{
  const auto rt = makeTrajectory({0.0, 0.1, -1.1, -1.0, -0.9});
  EXPECT_NEAR(computeMaxJointStep(rt), 1.2, 1e-9);
  EXPECT_NEAR(computeMedianStep(rt, "tip"), 2.0 * std::sin(0.05), 1e-9); // Chords of 0.1, 1.2, 0.1 and 0.1 rad at 1 m
  EXPECT_EQ(computeMaxJointStep(makeTrajectory({0.5})), 0.0);
}

TEST_F(TrajectoryTests, ValidatesBetweenWaypoints)
{
  EXPECT_TRUE(isTrajectoryValid(scene_, makeTrajectory({0.0, 1.0}), 0.01));
  EXPECT_FALSE(isTrajectoryValid(scene_, makeTrajectory({0.0, M_PI / 2.0}), 0.01)); // Collides at a waypoint
  EXPECT_FALSE(isTrajectoryValid(scene_, makeTrajectory({0.0, M_PI}), 0.01)); // Collides only between waypoints
  EXPECT_FALSE(isTrajectoryValid(scene_, makeTrajectory({0.0, -4.1}), 0.01)); // Joint limit
  EXPECT_FALSE(isTrajectoryValid(scene_, makeTrajectory({}), 0.01));
}

// ---- Start criteria and query file ----
// Two-joint planar arm on a base with two legs that are closer to each other than to the arm
class StartCriteriaTests : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto ball = [](const std::string &name) {
      return "<link name='" + name + "'><collision><geometry><sphere radius='0.05'/></geometry></collision></link>";
    };
    const auto joint = [](const std::string &name, const std::string &type, const std::string &parent,
                          const std::string &child, const std::string &xyz) {
      return "<joint name='" + name + "' type='" + type + "'><parent link='" + parent + "'/><child link='" + child +
             "'/><origin xyz='" + xyz + "'/><axis xyz='0 0 1'/><limit lower='-1' upper='3' effort='1' velocity='1'/></joint>";
    };
    const std::string urdf_xml = "<robot name='r'><link name='base'/><link name='l1'/><link name='l2'/>" + ball("leg1") +
        ball("leg2") + ball("tip") + joint("f1", "fixed", "base", "leg1", "0 3 0") +
        joint("f2", "fixed", "base", "leg2", "0 3.11 0") + joint("j1", "revolute", "base", "l1", "0 0 0") +
        joint("j2", "continuous", "l1", "l2", "1 0 0") + joint("ft", "fixed", "l2", "tip", "1 0 0") + "</robot>";
    const auto urdf_model = urdf::parseURDF(urdf_xml);
    ASSERT_TRUE(urdf_model);
    auto srdf_model = std::make_shared<srdf::Model>();
    ASSERT_TRUE(srdf_model->initString(*urdf_model, "<robot name='r'><group name='g'><joint name='j1'/><joint name='j2'/></group></robot>"));
    model_ = std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
    scene_ = std::make_shared<planning_scene::PlanningScene>(model_);
  }

  moveit::core::RobotState makeState(double q1, double q2)
  {
    moveit::core::RobotState state(model_);
    state.setToDefaultValues();
    state.setJointGroupPositions("g", std::vector<double>{q1, q2});
    state.update();
    return state;
  }

  moveit::core::RobotModelPtr model_;
  planning_scene::PlanningScenePtr scene_;
};

TEST_F(StartCriteriaTests, JointMarginIgnoresContinuousJoints)
{
  const auto *group = model_->getJointModelGroup("g");
  EXPECT_NEAR(computeJointMargin(makeState(0.0, 3.1), group), 0.25, 1e-9);
  EXPECT_NEAR(computeJointMargin(makeState(2.8, 0.0), group), 0.05, 1e-9);
  EXPECT_LT(computeJointMargin(makeState(3.2, 0.0), group), 0.0);
}

TEST_F(StartCriteriaTests, SelfClearanceCountsOnlyPairsWithTheArm)
{
  // Tip at (0, 2), leg1 at (0, 3): 0.9 m between the spheres. The legs are 0.01 m apart.
  EXPECT_NEAR(computeSelfClearance(*scene_, makeState(M_PI / 2.0, 0.0), "g"), 0.9, 1e-4);
  EXPECT_NEAR(computeSelfClearance(*scene_, makeState(M_PI / 2.0, 0.0), "g", {{"leg1", "tip"}}), 1.01, 1e-4);
}

TEST_F(StartCriteriaTests, QueryFileRoundTrip)
{
  QuerySet queries;
  queries.robot = "r";
  queries.planning_group = "g";
  queries.base_frame = "base";
  queries.ee_link = "tip";
  queries.seed = 7;
  queries.criteria.translational_manipulability = 1.0 / 3.0;
  queries.criteria.rotational_manipulability = 1.0 / 7.0;
  queries.criteria.self_clearance_ignored_pairs = {{"leg1", "tip"}};
  queries.joint_names = {"j1", "j2"};
  queries.reference_state = {{"j1", 0.0}, {"j2", 0.0}};
  Query query;
  query.start = {0.1, -1.0 / 3.0};
  GoalQuery goal;
  goal.pose.position.x = 2.0 / 3.0;
  goal.pose.orientation.w = 1.0;
  goal.ik_solution = {0.1, 0.2};
  query.goal = goal;
  TaskQuery task;
  task.grasp = goal;
  task.affordance = {"screw", Eigen::Vector3d::UnitY(), Eigen::Vector3d(0.1, 1.0 / 3.0, -2.0), 1.0 / 9.0, 1.0 / 11.0};
  Query query_without_task = query;
  query.task = task;
  queries.queries = {query, query_without_task};

  const std::string path = (std::filesystem::temp_directory_path() / "query_file_round_trip_test.yaml").string();
  writeQueries(queries, path);
  const QuerySet read = readQueries(path);
  std::filesystem::remove(path);

  EXPECT_EQ(read.robot, "r");
  EXPECT_EQ(read.seed, 7u);
  EXPECT_EQ(read.criteria.translational_manipulability, 1.0 / 3.0); // Exact, so that reruns use the same numbers
  EXPECT_EQ(read.criteria.rotational_manipulability, 1.0 / 7.0);
  EXPECT_EQ(read.criteria.self_clearance_ignored_pairs, queries.criteria.self_clearance_ignored_pairs);
  ASSERT_EQ(read.queries.size(), 2u);
  EXPECT_FALSE(read.queries[1].task.has_value());
  ASSERT_TRUE(read.queries[0].task.has_value());
  const auto &read_task = *read.queries[0].task;
  EXPECT_EQ(read_task.grasp.pose, task.grasp.pose);
  EXPECT_EQ(read_task.grasp.ik_solution, task.grasp.ik_solution);
  EXPECT_EQ(read_task.affordance.type, "screw");
  EXPECT_EQ(read_task.affordance.axis, task.affordance.axis);
  EXPECT_EQ(read_task.affordance.location, task.affordance.location);
  EXPECT_EQ(read_task.affordance.pitch, 1.0 / 9.0);
  EXPECT_EQ(read_task.affordance.displacement, 1.0 / 11.0);
  EXPECT_EQ(read.queries[0].start, query.start);
  EXPECT_EQ(read.queries[0].goal.pose, goal.pose);
  EXPECT_EQ(getStartState(model_, read, read.queries[0]).getVariablePosition("j2"), -1.0 / 3.0);
}

TEST(ManipulabilityTests, SeparatesTranslationAndRotation)
{
  // Three prismatic joints along x, y, z carry three revolute ones with intersecting axes z, y, x
  std::string urdf_xml = "<robot name='r'><link name='l0'/>", group;
  const std::vector<std::string> axes = {"1 0 0", "0 1 0", "0 0 1", "0 0 1", "0 1 0", "1 0 0"};
  for (int i = 1; i <= 6; ++i)
  {
    const std::string n = std::to_string(i);
    urdf_xml += "<link name='l" + n + "'/><joint name='j" + n + "' type='" + (i <= 3 ? "prismatic" : "revolute") +
                "'><parent link='l" + std::to_string(i - 1) + "'/><child link='l" + n + "'/><axis xyz='" + axes[i - 1] +
                "'/><limit lower='-2' upper='2' effort='1' velocity='1'/></joint>";
  }
  const auto urdf_model = urdf::parseURDF(urdf_xml + "</robot>");
  ASSERT_TRUE(urdf_model);
  auto srdf_model = std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf_model->initString(
      *urdf_model, "<robot name='r'><group name='g'><chain base_link='l0' tip_link='l6'/></group></robot>"));
  const auto model = std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  state.setVariablePosition("j5", 1.0);
  state.update();

  const auto m = computeManipulability(state, model->getJointModelGroup("g"), "l6");
  EXPECT_NEAR(m.translational, 1.0, 1e-9);
  EXPECT_NEAR(m.rotational, std::cos(1.0), 1e-9); // Singular at 90 deg, where the axes of j4 and j6 align
}

TEST(AffordanceSamplingTests, StaysInRanges)
{
  const AffordanceRanges ranges = {0.14, 0.84, 0.44, 0.66, 0.23, 0.45, 0.14, 1.5, 4.5, 0.001, 0.01};
  const Eigen::Vector3d grasp(0.3, -0.2, 0.5);
  std::mt19937 gen(1);
  Eigen::Vector3d mean_axis = Eigen::Vector3d::Zero();
  for (int i = 0; i < 1000; ++i)
  {
    for (const std::string type : {"rotation", "translation", "screw"})
    {
      const auto a = sampleAffordance(type, grasp, ranges, gen);
      mean_axis += a.axis / 3000.0;
      EXPECT_NEAR(a.axis.norm(), 1.0, 1e-12);
      if (type == "translation")
      {
        EXPECT_GE(a.displacement, 0.23);
        EXPECT_LE(a.displacement, 0.45);
        continue;
      }
      EXPECT_NEAR(a.axis.dot(grasp - a.location), 0.0, 1e-12); // Perpendicular, so this is the distance to the axis:
      const double radius = (grasp - a.location).norm();
      if (type == "screw")
      {
        EXPECT_NEAR(radius, 0.14, 1e-9);
        EXPECT_GE(a.displacement, 1.5);
        EXPECT_LE(a.displacement, 4.5);
        EXPECT_GE(2.0 * M_PI * a.pitch, 0.001 - 1e-12); // Travel per turn
        EXPECT_LE(2.0 * M_PI * a.pitch, 0.01 + 1e-12);
        continue;
      }
      EXPECT_GE(radius, 0.14 - 1e-9);
      EXPECT_LE(radius, 0.84 + 1e-9);
      EXPECT_GE(radius * a.displacement, 0.44 - 1e-9);
      EXPECT_LE(radius * a.displacement, 0.66 + 1e-9);
    }
  }
  EXPECT_LT(mean_axis.norm(), 0.05); // No preferred direction
  EXPECT_THROW(sampleAffordance("other", grasp, ranges, gen), std::runtime_error);
}

// Function not unit-tested here are verified using other approaches
