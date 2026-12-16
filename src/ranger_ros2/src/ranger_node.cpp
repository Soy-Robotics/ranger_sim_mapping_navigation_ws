#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <ugv_sdk/mobile_robot/ranger_robot.hpp>

namespace {
using westonrobot::RangerInterface;
using westonrobot::RangerCoreState;
using westonrobot::SdkTimePoint;
using Clock = SdkTimePoint::clock;
constexpr double kFeedbackTimeout = 0.3;
constexpr double kCommandTimeout = 0.3;
constexpr double kWheelbase = 0.494;
constexpr double kTrack = 0.370;
constexpr double kParallelSteerLimit = 1.570;
constexpr double kAckermannSteerLimit = 0.698;
constexpr double kModeSwitchStandstill = 0.20;
constexpr double kLinearLimit = 0.15;
constexpr double kNavigationForwardLimit = 0.50;
constexpr double kAngularLimit = 0.30;

bool fresh(SdkTimePoint stamp, SdkTimePoint now, double timeout) {
  return stamp != SdkTimePoint{} &&
         std::chrono::duration<double>(now - stamp).count() < timeout;
}

bool planar(const geometry_msgs::msg::Twist& command, bool allow_ackermann_arcs) {
  return std::isfinite(command.linear.x) && std::isfinite(command.linear.y) &&
         std::isfinite(command.angular.z) && command.linear.z == 0.0 &&
         command.angular.x == 0.0 && command.angular.y == 0.0 &&
         (command.angular.z == 0.0 ||
          (command.linear.y == 0.0 && (command.linear.x == 0.0 || allow_ackermann_arcs)));
}

double ackermannSteering(double curvature) {
  // Invert the steering-to-yaw-rate relationship used by Ranger odometry.
  const double sine = std::abs(curvature) * kWheelbase / 2.0;
  if (!(sine < 1.0)) return std::copysign(M_PI / 2.0, curvature);
  const double cosine = std::sqrt(1.0 - sine * sine);
  return std::copysign(std::atan2(kWheelbase * sine, kWheelbase * cosine - kTrack * sine),
                       curvature);
}

class RangerNode : public rclcpp::Node {
 public:
  RangerNode() : Node("ranger_node"), tf_(*this) {
    port_ = declare_parameter<std::string>("port", "can2");
    read_only_ = declare_parameter("read_only", true);
    publish_tf_ = declare_parameter("publish_odom_tf", true);
    allow_ackermann_arcs_ = declare_parameter("allow_ackermann_arcs", false);
    parallel_translation_ = declare_parameter("parallel_translation", false);
    max_linear_ = declare_parameter("max_linear_speed", kLinearLimit);
    max_angular_ = declare_parameter("max_angular_speed", kAngularLimit);
    max_nav_forward_ = declare_parameter("max_nav_forward_speed", 0.0);
    if (max_nav_forward_ == 0.0) max_nav_forward_ = max_linear_;

    velocity_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 1, [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) { command(msg); });
    odom_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 2);
    battery_ = create_publisher<sensor_msgs::msg::BatteryState>("/ranger/battery", 1);
    const auto latched = rclcpp::QoS(1).transient_local();
    status_ = create_publisher<std_msgs::msg::String>("/ranger/status", latched);
    ready_ = create_publisher<std_msgs::msg::Bool>("/base/motion_ready", latched);
  }

  int run() {
    const bool ackermann_navigation = allow_ackermann_arcs_ && !parallel_translation_;
    const double forward_limit = ackermann_navigation ? kNavigationForwardLimit : max_linear_;
    if (!(max_linear_ > 0.0 && max_linear_ <= kLinearLimit &&
          max_angular_ > 0.0 && max_angular_ <= kAngularLimit &&
          max_nav_forward_ > 0.0 && max_nav_forward_ <= forward_limit)) {
      RCLCPP_FATAL(get_logger(), "Invalid Ranger speed limits");
      return 1;
    }
    if (!robot_.Connect(port_)) {
      RCLCPP_FATAL_STREAM(get_logger(), "Cannot open SocketCAN " << port_);
      return 1;
    }
    RCLCPP_INFO_STREAM(get_logger(), "Ranger Mini v3 on " << port_ << (read_only_ ? " (read only)" : ""));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(get_node_base_interface());
    rclcpp::WallRate loop(50);
    while (rclcpp::ok()) {
      executor.spin_some();
      update(robot_.GetRobotState(), Clock::now());
      loop.sleep();
    }
    if (commanded_) stop();
    return 0;
  }

 private:
  void command(const geometry_msgs::msg::Twist::ConstSharedPtr& msg) {
    const bool ackermann_navigation = allow_ackermann_arcs_ && !parallel_translation_;
    if (!planar(*msg, ackermann_navigation) || (ackermann_navigation && msg->linear.y != 0.0)) {
      command_stamp_ = {};
      return;
    }
    target_ = *msg;
    command_stamp_ = Clock::now();
  }

  void stop() { robot_.SetMotionCommand(0.0, 0.0, 0.0); }

  void drive(const RangerCoreState& state, SdkTimePoint now) {
    if (!fresh(command_stamp_, now, kCommandTimeout)) {
      stop();
      return;
    }
    const double x = target_.linear.x;
    const double y = target_.linear.y;
    const double z = target_.angular.z;
    if (x == 0.0 && y == 0.0 && z == 0.0) {
      stop();
      return;
    }
    const auto mode = z != 0.0 && x == 0.0 ? RangerInterface::kSpinning
                               : (parallel_translation_ || y != 0.0 ? RangerInterface::kParallel
                                           : RangerInterface::kDualAckerman);
    const double ackermann_steer =
        mode == RangerInterface::kDualAckerman ? ackermannSteering(z / x) : 0.0;
    if (std::abs(ackermann_steer) > kAckermannSteerLimit) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ranger cannot execute the requested turning radius");
      stop();
      return;
    }
    if (state.motion_mode_state.motion_mode != mode ||
        state.motion_mode_state.mode_changing != 0) {
      const auto& motion = state.motion_state;
      const bool standstill_confirmed = !allow_ackermann_arcs_ ||
          (stopped_since_ != SdkTimePoint{} &&
           std::chrono::duration<double>(state.motion_stamp - stopped_since_).count() >=
               kModeSwitchStandstill);
      if (state.motion_mode_state.mode_changing == 0 &&
          std::abs(motion.linear_velocity) <= 0.01 &&
          std::abs(motion.angular_velocity) <= 0.02 &&
          standstill_confirmed &&
          !fresh(request_stamp_, now, 0.2)) {
        robot_.SetMotionMode(mode);
        request_stamp_ = now;
      } else {
        stop();
      }
      return;
    }
    if (mode == RangerInterface::kSpinning) {
      robot_.SetMotionCommand(0.0, 0.0, std::max(-max_angular_, std::min(z, max_angular_)));
    } else if (mode == RangerInterface::kDualAckerman) {
      const double limit = x > 0.0 && allow_ackermann_arcs_ ? max_nav_forward_ : max_linear_;
      double scale = std::min(1.0, limit / std::abs(x));
      if (z != 0.0) scale = std::min(scale, max_angular_ / std::abs(z));
      robot_.SetMotionCommand(scale * x, ackermann_steer, 0.0);
    } else {
      const double sign = std::copysign(1.0, x == 0.0 ? y : x);
      const double speed = sign * std::min(std::hypot(x, y), max_linear_);
      const double angle = x == 0.0 ? kParallelSteerLimit
                                    : std::atan2(sign * y, std::abs(x));
      const double steering = std::max(-kParallelSteerLimit, std::min(angle, kParallelSteerLimit));
      robot_.SetMotionCommand(speed, steering, 0.0);
    }
  }

  void update(const RangerCoreState& state, SdkTimePoint now) {
    const bool system = fresh(state.system_stamp, now, kFeedbackTimeout);
    const bool mode = fresh(state.mode_stamp, now, kFeedbackTimeout);
    const bool motion = fresh(state.motion_stamp, now, kFeedbackTimeout);
    const auto& sys = state.system_state;
    const bool healthy = system && motion && mode && sys.vehicle_state == VEHICLE_STATE_NORMAL &&
                         sys.error_code == 0;
    const bool can_control = system && sys.control_mode == CONTROL_MODE_CAN;
    const bool ready = !read_only_ && healthy && can_control;
    const auto& feedback = state.motion_state;
    if (ready && state.motion_mode_state.mode_changing == 0 &&
        std::abs(feedback.linear_velocity) <= 0.01 && std::abs(feedback.angular_velocity) <= 0.02) {
      if (stopped_since_ == SdkTimePoint{} || state.motion_stamp < stopped_since_) {
        stopped_since_ = state.motion_stamp;
      }
    } else {
      stopped_since_ = {};
    }
    if (ready) {
      drive(state, now);
    } else {
      command_stamp_ = {};
      if (!read_only_ && can_control) stop();
      if (!read_only_ && healthy && sys.control_mode == CONTROL_MODE_STANDBY &&
          !fresh(enable_stamp_, now, 1.0)) {
        robot_.EnableCommandedMode();
        enable_stamp_ = now;
      }
    }
    commanded_ = ready;
    if (motion && mode) publishOdometry(state);
    else last_motion_stamp_ = {};
    if (!fresh(report_stamp_, now, 0.1)) {
      publishStatus(state, system, motion, mode, ready);
      report_stamp_ = now;
    }
  }

  void publishStatus(const RangerCoreState& state, bool system, bool motion,
                     bool mode, bool ready) {
    std_msgs::msg::Bool readiness;
    readiness.data = ready;
    ready_->publish(readiness);
    std::ostringstream out;
    out << std::boolalpha << "port=" << port_ << " read_only=" << read_only_
        << " system_fresh=" << system << " motion_fresh=" << motion
        << " mode_fresh=" << mode << " motion_ready=" << ready;
    if (mode) {
      out << " motion_mode=" << int(state.motion_mode_state.motion_mode)
          << " mode_changing=" << int(state.motion_mode_state.mode_changing);
    }
    if (system) {
      const auto& sys = state.system_state;
      sensor_msgs::msg::BatteryState battery;
      battery.header.stamp = get_clock()->now();
      battery.voltage = sys.battery_voltage;
      battery.present = true;
      battery.current = battery.temperature = battery.charge = battery.capacity =
          battery.design_capacity = battery.percentage = std::nanf("");
      battery_->publish(battery);
      out << " vehicle_state=" << int(sys.vehicle_state) << " control_mode="
          << int(sys.control_mode) << " battery_voltage=" << sys.battery_voltage
          << " error_code=" << sys.error_code;
    }
    std_msgs::msg::String status;
    status.data = out.str();
    status_->publish(status);
  }

  void publishOdometry(const RangerCoreState& state) {
    if (state.motion_stamp == last_motion_stamp_) return;
    const auto& current = state.motion_state;
    const double speed = current.linear_velocity;
    const double angle = current.steering_angle;
    nav_msgs::msg::Odometry msg;
    auto& twist = msg.twist.twist;
    switch (state.motion_mode_state.motion_mode) {
      case RangerInterface::kParallel:
        twist.linear.x = speed * std::cos(angle);
        twist.linear.y = speed * std::sin(angle);
        break;
      case RangerInterface::kSideSlip:
        twist.linear.y = speed;
        break;
      case RangerInterface::kSpinning:
        twist.angular.z = current.angular_velocity;
        break;
      case RangerInterface::kDualAckerman: {
        twist.linear.x = speed;
        const double sine = std::sin(std::abs(angle));
        const double steer = std::atan2(kWheelbase * sine,
                                       kWheelbase * std::cos(angle) + kTrack * sine);
        twist.angular.z = 2.0 * speed * std::sin(std::copysign(steer, angle)) / kWheelbase;
        break;
      }
      case RangerInterface::kPark:
        break;
      default:
        last_motion_stamp_ = {};
        return;
    }
    const double dt = std::chrono::duration<double>(state.motion_stamp - last_motion_stamp_).count();
    if (last_motion_stamp_ != SdkTimePoint{} && dt > 0.0 && dt < kFeedbackTimeout) {
      const double middle_yaw = yaw_ + 0.5 * twist.angular.z * dt;
      x_ += (twist.linear.x * std::cos(middle_yaw) -
             twist.linear.y * std::sin(middle_yaw)) * dt;
      y_ += (twist.linear.x * std::sin(middle_yaw) +
             twist.linear.y * std::cos(middle_yaw)) * dt;
      yaw_ += twist.angular.z * dt;
      yaw_ = std::atan2(std::sin(yaw_), std::cos(yaw_));
    }
    last_motion_stamp_ = state.motion_stamp;
    msg.header.stamp = get_clock()->now();
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";
    msg.pose.pose.position.x = x_;
    msg.pose.pose.position.y = y_;
    msg.pose.pose.orientation.z = std::sin(yaw_ / 2.0);
    msg.pose.pose.orientation.w = std::cos(yaw_ / 2.0);
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05;
    msg.pose.covariance[35] = 0.10;
    msg.twist.covariance[0] = msg.twist.covariance[7] = msg.twist.covariance[35] = 0.05;
    for (int index : {14, 21, 28}) {
      msg.pose.covariance[index] = msg.twist.covariance[index] = 1e6;
    }
    odom_->publish(msg);
    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = msg.header;
      transform.child_frame_id = msg.child_frame_id;
      transform.transform.translation.x = x_;
      transform.transform.translation.y = y_;
      transform.transform.rotation = msg.pose.pose.orientation;
      tf_.sendTransform(transform);
    }
  }

  westonrobot::RangerRobot robot_{westonrobot::RangerRobot::Variant::kRangerMiniV3};
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_;
  std::string port_;
  bool read_only_, publish_tf_, allow_ackermann_arcs_, parallel_translation_, commanded_ = false;
  double max_linear_, max_angular_, max_nav_forward_;
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
  geometry_msgs::msg::Twist target_;
  SdkTimePoint command_stamp_{}, request_stamp_{}, enable_stamp_{}, report_stamp_{};
  SdkTimePoint last_motion_stamp_{};
  SdkTimePoint stopped_since_{};
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const int result = std::make_shared<RangerNode>()->run();
  rclcpp::shutdown();
  return result;
}
