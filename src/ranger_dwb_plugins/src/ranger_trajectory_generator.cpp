#include <cmath>
#include <optional>

#include <dwb_plugins/standard_traj_generator.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace ranger_dwb_plugins {

class RangerTrajectoryGenerator : public dwb_plugins::StandardTrajectoryGenerator {
 public:
  void startNewIteration(const nav_2d_msgs::msg::Twist2D & current_velocity) override {
    dwb_plugins::StandardTrajectoryGenerator::startNewIteration(current_velocity);
    // Always evaluate an explicit stop, including grids with no exact zero.
    next_ = nav_2d_msgs::msg::Twist2D{};
  }

  bool hasMoreTwists() override { return next_.has_value(); }

  nav_2d_msgs::msg::Twist2D nextTwist() override {
    const auto result = *next_;
    advance();
    return result;
  }

 private:
  void advance() {
    next_.reset();
    while (dwb_plugins::StandardTrajectoryGenerator::hasMoreTwists()) {
      auto twist = dwb_plugins::StandardTrajectoryGenerator::nextTwist();
      // The chassis mode selector checks exact zeros, so normalize sampling noise.
      if (std::abs(twist.x) < 1e-4) twist.x = 0.0;
      if (std::abs(twist.y) < 1e-4) twist.y = 0.0;
      if (std::abs(twist.theta) < 1e-4) twist.theta = 0.0;
      const bool translating = twist.x != 0.0 || twist.y != 0.0;
      const bool rotating = twist.theta != 0.0;
      // The Ranger can translate in parallel-steering mode or spin, but cannot
      // combine translation with yaw rate in one command.
      if (translating == rotating) continue;
      next_ = twist;
      return;
    }
  }

  std::optional<nav_2d_msgs::msg::Twist2D> next_;
};

}  // namespace ranger_dwb_plugins

PLUGINLIB_EXPORT_CLASS(ranger_dwb_plugins::RangerTrajectoryGenerator,
                       dwb_core::TrajectoryGenerator)
