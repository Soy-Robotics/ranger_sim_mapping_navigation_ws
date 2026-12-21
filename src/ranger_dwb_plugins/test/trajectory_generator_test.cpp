#include <cmath>
#include <vector>

#include <gtest/gtest.h>
#include <dwb_core/trajectory_generator.hpp>
#include <dwb_core/trajectory_critic.hpp>
#include <nav_2d_msgs/msg/twist2_d.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

TEST(RangerTrajectoryGenerator, produces_only_driveable_commands) {
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("dwb.min_vel_x", 0.0),
      rclcpp::Parameter("dwb.max_vel_x", 0.5),
      rclcpp::Parameter("dwb.min_vel_y", -0.25),
      rclcpp::Parameter("dwb.max_vel_y", 0.25),
      rclcpp::Parameter("dwb.max_vel_theta", 0.3),
      rclcpp::Parameter("dwb.acc_lim_x", 2.5),
      rclcpp::Parameter("dwb.acc_lim_y", 0.5),
      rclcpp::Parameter("dwb.acc_lim_theta", 0.6),
      rclcpp::Parameter("dwb.decel_lim_x", -2.5),
      rclcpp::Parameter("dwb.decel_lim_y", -0.5),
      rclcpp::Parameter("dwb.decel_lim_theta", -0.6),
      rclcpp::Parameter("dwb.min_speed_xy", 0.0),
      rclcpp::Parameter("dwb.max_speed_xy", 0.5),
      rclcpp::Parameter("dwb.min_speed_theta", 0.0),
      rclcpp::Parameter("dwb.vx_samples", 20),
      rclcpp::Parameter("dwb.vy_samples", 7),
      rclcpp::Parameter("dwb.vtheta_samples", 21),
  });
  auto node = rclcpp_lifecycle::LifecycleNode::make_shared("ranger_gen_test", options);
  pluginlib::ClassLoader<dwb_core::TrajectoryGenerator> loader(
      "dwb_core", "dwb_core::TrajectoryGenerator");
  auto generator = loader.createSharedInstance(
      "ranger_dwb_plugins::RangerTrajectoryGenerator");
  generator->initialize(node, "dwb");
  nav_2d_msgs::msg::Twist2D zero;
  const auto twists = generator->getTwists(zero);
  ASSERT_FALSE(twists.empty());
  bool saw_lateral = false;
  bool saw_spin = false;
  bool saw_forward = false;
  for (const auto & twist : twists) {
    EXPECT_FALSE((twist.x != 0.0 || twist.y != 0.0) && twist.theta != 0.0);
    EXPECT_LE(std::hypot(twist.x, twist.y), 0.5001);
    EXPECT_LE(std::abs(twist.y), 0.2501);
    EXPECT_LE(std::abs(twist.theta), 0.3001);
    saw_lateral |= std::abs(twist.y) > 1e-4;
    saw_spin |= std::abs(twist.theta) > 1e-4;
    saw_forward |= twist.x > 1e-4;
  }
  EXPECT_TRUE(saw_lateral);
  EXPECT_TRUE(saw_spin);
  EXPECT_TRUE(saw_forward);
  rclcpp::shutdown();
}

TEST(RangerMotionCritic, recenters_then_brakes_and_holds_turn_direction) {
  rclcpp::init(0, nullptr);
  auto node = rclcpp_lifecycle::LifecycleNode::make_shared("ranger_motion_test");
  pluginlib::ClassLoader<dwb_core::TrajectoryCritic> loader(
      "dwb_core", "dwb_core::TrajectoryCritic");
  auto critic = loader.createSharedInstance("ranger_dwb_plugins::RangerMotionCritic");
  critic->initialize(node, "RangerMotion", "FollowPath", nullptr);
  geometry_msgs::msg::Pose2D p, goal;
  nav_2d_msgs::msg::Twist2D zero;
  nav_2d_msgs::msg::Path2D path;
  dwb_msgs::msg::Trajectory2D stop, approach, cw, ccw;
  approach.velocity.x = 0.0333;
  approach.velocity.y = 0.05;
  cw.velocity.theta = -0.24;
  ccw.velocity.theta = 0.24;

  // Recorded stop 0.101 m away, approximately 177 degrees out of alignment.
  p.x = 0.093563; p.y = 1.610080; p.theta = 3.255519;
  goal.x = 0.027196; goal.y = 1.533821; goal.theta = 0.168114;
  ASSERT_TRUE(critic->prepare(p, zero, goal, path));
  EXPECT_LT(critic->scoreTrajectory(approach), critic->scoreTrajectory(stop));
  EXPECT_LT(critic->scoreTrajectory(approach), critic->scoreTrajectory(cw));
  critic->debrief(approach.velocity);
  p.x = goal.x + 0.03; p.y = goal.y + 0.03;
  ASSERT_TRUE(critic->prepare(p, approach.velocity, goal, path));
  EXPECT_LT(critic->scoreTrajectory(stop), critic->scoreTrajectory(ccw));
  critic->debrief(zero);
  ASSERT_TRUE(critic->prepare(p, zero, goal, path));
  EXPECT_LT(critic->scoreTrajectory(ccw), critic->scoreTrajectory(stop));
  critic->debrief(ccw.velocity);

  // Periodic replanning, yaw wraps across pi, position fluctuates inside hysteresis.
  critic->reset();
  p.theta = goal.theta + 3.16;
  p.x = goal.x + 0.07;
  ASSERT_TRUE(critic->prepare(p, zero, goal, path));
  EXPECT_LT(critic->scoreTrajectory(ccw), critic->scoreTrajectory(cw));
  EXPECT_LT(critic->scoreTrajectory(ccw), critic->scoreTrajectory(approach));
  critic->debrief(ccw.velocity);
  // With 3 cm lateral error this is 8.17 cm from the goal: outside
  // the new tolerance but inside the previous 8.5 cm yaw-only latch.
  p.x = goal.x + 0.076;
  ASSERT_TRUE(critic->prepare(p, ccw.velocity, goal, path));
  EXPECT_LT(critic->scoreTrajectory(stop), critic->scoreTrajectory(ccw));
  critic->debrief(zero);
  ASSERT_TRUE(critic->prepare(p, zero, goal, path));
  EXPECT_LT(critic->scoreTrajectory(approach), critic->scoreTrajectory(ccw));
  rclcpp::shutdown();
}
