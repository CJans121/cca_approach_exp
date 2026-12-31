#include <gtest/gtest.h>
#include "motion_planning_exp_utils/motion_planning_exp_utils.hpp"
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

  EXPECT_NEAR(computeJointTrajectoryLength(traj), 2.0, 1e-6);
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
  EXPECT_NEAR(computeJointTrajectoryLength(traj), expected, 1e-6);
}

// ---- Max joint delta ----
TEST(MetricsTests, MaxJointDelta)
{
  trajectory_msgs::msg::JointTrajectory traj;
  traj.joint_names = {"j1", "j2"};
  trajectory_msgs::msg::JointTrajectoryPoint a, b, c;
  a.positions = {0.0, 0.0};
  b.positions = {1.0, 5.0};
  c.positions = {2.0, 5.0};
  traj.points = {a, b, c};

  EXPECT_NEAR(computeMaxJointDelta(traj), 5.0, 1e-6);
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

TEST_F(TrajectoryTests, ValidatesBetweenWaypoints)
{
  EXPECT_TRUE(isTrajectoryValid(scene_, makeTrajectory({0.0, 1.0}), 0.01));
  EXPECT_FALSE(isTrajectoryValid(scene_, makeTrajectory({0.0, M_PI / 2.0}), 0.01)); // Collides at a waypoint
  EXPECT_FALSE(isTrajectoryValid(scene_, makeTrajectory({0.0, M_PI}), 0.01)); // Collides only between waypoints
  EXPECT_FALSE(isTrajectoryValid(scene_, makeTrajectory({0.0, -4.1}), 0.01)); // Joint limit
  EXPECT_FALSE(isTrajectoryValid(scene_, makeTrajectory({}), 0.01));
}

// Function not unit-tested here are verified using other approaches
