#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include <dwb_core/trajectory_critic.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace ranger_dwb_plugins
{
using Pose = geometry_msgs::msg::Pose2D;
using Twist = nav_2d_msgs::msg::Twist2D;
using Clock = std::chrono::steady_clock;

// Parallel steering follows a point on the path independently of body yaw.
// The goal checker alone declares arrival. BaseObstacle still checks every rollout.
class RangerMotionCritic : public dwb_core::TrajectoryCritic
{
public:
  void onInit() override
  {
    auto node = node_.lock();
    auto read = [&](const std::string & key, double value) {
        auto param = dwb_plugin_name_ + "." + name_ + "." + key;
        if (!node->has_parameter(param)) node->declare_parameter(param, value);
        return node->get_parameter(param).as_double();
      };
    // Never latch yaw-only control outside the configured XY tolerance.
    const auto tolerance_key = dwb_plugin_name_ + ".xy_goal_tolerance";
    if (!node->has_parameter(tolerance_key)) node->declare_parameter(tolerance_key, 0.08);
    const double tolerance = node->get_parameter(tolerance_key).as_double();
    if (!(tolerance > 0.)) throw std::invalid_argument("Invalid XY goal tolerance");
    align_exit_ = std::min(0.085, tolerance);
    align_enter_ = std::min(0.055, 0.7 * align_exit_);
    lookahead_ = read("lookahead", 0.65);
    cruise_ = read("cruise", 0.36);
    turn_rate_ = read("turn_rate", 0.24);
    if (!(lookahead_ > 0. && cruise_ > 0. && turn_rate_ > 0.)) {
      throw std::invalid_argument("RangerMotion limits must be positive");
    }
  }

  bool prepare(const Pose & p, const Twist & vel, const Pose & goal,
    const nav_2d_msgs::msg::Path2D & path) override
  {
    // DWB resets critics even on periodic plan refresh. Keep hysteresis only
    // for a continuous control stream tracking the same endpoint.
    const bool continuous = Clock::now() - stamp_ < std::chrono::milliseconds(250) &&
      distance(goal, goal_) < 0.08 && std::abs(wrap(goal.theta - goal_.theta)) < 0.20;
    if (!continuous) {
      last_ = vel;
      aligning_ = false;
      facing_ = false;
    }
    goal_ = goal;
    const double d = distance(p, goal);
    aligning_ = d <= (aligning_ ? align_exit_ : align_enter_);
    const bool terminal = d <= 0.35;
    Pose target = goal;
    if (!terminal && !path.poses.empty()) {
      auto it = std::min_element(path.poses.begin(), path.poses.end(),
        [&](const Pose & a, const Pose & b) {return distance(a, p) < distance(b, p);});
      for (; it != path.poses.end(); ++it) {
        target = *it;
        if (distance(target, p) >= lookahead_) break;
      }
    }
    const double bearing = wrap(std::atan2(target.y - p.y, target.x - p.x) - p.theta);
    // No reverse samples. Turn to put a rearward waypoint within forward reach.
    facing_ = !aligning_ && std::abs(bearing) > (facing_ ? 1.10 : 1.59);
    const bool spin = aligning_ || facing_;
    const double speed = std::hypot(vel.x, vel.y);
    desired_ = Twist{};
    braking_ = spin ? (speed > 0.012 || std::hypot(last_.x, last_.y) > 0.001) :
      (std::abs(vel.theta) > 0.02 || std::abs(last_.theta) > 0.001);
    precise_ = terminal || spin || braking_;
    if (braking_) return true;
    if (spin) {
      double error = aligning_ ? wrap(goal.theta - p.theta) : bearing;
      if (std::abs(error) > 3.04) {
        const double ref = std::abs(last_.theta) > 0.01 ? last_.theta : vel.theta;
        error = std::copysign(std::abs(error), std::abs(ref) > 0.01 ? ref : 1.0);
      }
      desired_.theta = std::clamp(0.8 * error, -turn_rate_, turn_rate_);
    } else {
      const double c = std::max(0., std::cos(bearing)), s = std::sin(bearing);
      const double v = std::min({cruise_, std::max(0.04, 0.58 * d),
        0.24 / std::max(0.01, std::abs(s))});
      desired_.x = v * c;
      desired_.y = v * s;
    }
    return true;
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj) override
  {
    const Twist & v = traj.velocity;
    // A full stop is available before any change of chassis mode. Use
    // continuous errors so one grid cell cannot pin the robot at the boundary.
    if (braking_) return 10000. * delta(v, desired_);
    // A fixed velocity step produces much larger steering changes at low speed.
    // Penalize a heading jump without assigning any heading to a stopped wheel.
    const double speed = std::hypot(v.x, v.y);
    const double previous = std::hypot(last_.x, last_.y);
    double steering = 0.;
    if (speed > 0.06 && previous > 0.06) {
      const double cosine = (v.x * last_.x + v.y * last_.y) / (speed * previous);
      steering = 12. * std::clamp(1. - cosine, 0., 0.10);
    }
    if (precise_) return 2100. * delta(v, desired_) + 240. * delta(v, last_) + steering;
    return 210. * delta(v, desired_) + 330. * delta(v, last_) + steering;
  }

  void debrief(const Twist & cmd) override
  {
    last_ = cmd;
    stamp_ = Clock::now();
  }

private:
  static double wrap(double x) {return std::atan2(std::sin(x), std::cos(x));}
  static double distance(const Pose & a, const Pose & b) {return std::hypot(a.x-b.x, a.y-b.y);}
  static double square(double x) {return x*x;}
  static double delta(const Twist & a, const Twist & b)
  {
    return square(a.x-b.x) + square(a.y-b.y) + square(a.theta-b.theta);
  }

  double align_enter_{}, align_exit_{};
  double lookahead_{}, cruise_{}, turn_rate_{};
  bool aligning_{false}, facing_{false}, precise_{false}, braking_{false};
  Twist desired_, last_;
  Pose goal_;
  Clock::time_point stamp_{};
};
}  // namespace ranger_dwb_plugins

PLUGINLIB_EXPORT_CLASS(ranger_dwb_plugins::RangerMotionCritic, dwb_core::TrajectoryCritic)
