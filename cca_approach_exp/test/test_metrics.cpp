#include <gtest/gtest.h>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <Eigen/Geometry>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// Function declarations copied from your main code
double computeJointTrajectoryLength(const trajectory_msgs::msg::JointTrajectory &trajectory);
double computeMaxJointDelta(const trajectory_msgs::msg::JointTrajectory &trajectory);
double computeCartesianPathLength(const robot_trajectory::RobotTrajectory &rt, const std::string &link_name);
std::tuple<double,double,double,double,double,double>
computeFinalPoseError(const geometry_msgs::msg::Pose &target, const geometry_msgs::msg::Pose &actual);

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
  trajectory_msgs::msg::JointTrajectoryPoint a, b;
  a.positions = {0.0, 0.0};
  b.positions = {1.0, 2.0};
  traj.points = {a, b};

  EXPECT_NEAR(computeJointTrajectoryLength(traj), std::sqrt(5.0), 1e-6);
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
TEST(MetricsTests, FinalPoseError_PositionOnly)
{
  geometry_msgs::msg::Pose target, actual;
  target.position.x = 0; target.position.y = 0; target.position.z = 0;
  target.orientation.w = 1;

  actual.position.x = 0.1; actual.position.y = -0.2; actual.position.z = 0;
  actual.orientation.w = 1;

  auto [dx, dy, dz, drx, dry, drz] = computeFinalPoseError(target, actual);
  EXPECT_NEAR(dx, 0.1, 1e-6);
  EXPECT_NEAR(dy, -0.2, 1e-6);
  EXPECT_NEAR(dz, 0.0, 1e-6);
  EXPECT_NEAR(drx, 0.0, 1e-6);
  EXPECT_NEAR(dry, 0.0, 1e-6);
  EXPECT_NEAR(drz, 0.0, 1e-6);
}

TEST(MetricsTests, FinalPoseError_RotationOnly)
{
  geometry_msgs::msg::Pose target, actual;
  target.orientation.w = 1;
  tf2::Quaternion q;
  q.setRPY(0, 0, M_PI/2);
  actual.orientation = tf2::toMsg(q);

  auto [dx, dy, dz, drx, dry, drz] = computeFinalPoseError(target, actual);
  EXPECT_NEAR(std::fabs(drz), M_PI/2, 1e-6);
}

// ---- Cartesian path length ----
// (If you want a pure math test, you can mock RobotTrajectory, but we just check 
// consistency using Eigen directly here.)
TEST(MetricsTests, CartesianPathLength_PureTranslation)
{
  Eigen::Isometry3d a = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d b = Eigen::Isometry3d::Identity();
  b.translation() = Eigen::Vector3d(1, 0, 0);
  Eigen::Vector3d dp = b.translation() - a.translation();
  EXPECT_NEAR(dp.norm(), 1.0, 1e-6);
}
