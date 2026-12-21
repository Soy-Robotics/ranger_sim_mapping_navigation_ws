// Keep original simulation timestamps. Never repeat data during a pause.
#include <cstdlib>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

class SimTiming final : public rclcpp::Node {
  using Clock = rosgraph_msgs::msg::Clock;
  using Joints = sensor_msgs::msg::JointState;
  int64_t prev_clock_ = -1, prev_joints_ = -1;
  rclcpp::Publisher<Clock>::SharedPtr clock_pub_;
  rclcpp::Publisher<Joints>::SharedPtr joint_pub_;
  rclcpp::Subscription<Clock>::SharedPtr clock_sub_;
  rclcpp::Subscription<Joints>::SharedPtr joint_sub_;

  static bool due(int64_t t, int64_t &last, int64_t period) {
    if (last >= 0 && t >= last && t - last < period) return false;
    last = t;
    return true;
  }
 public:
  SimTiming() : Node("ranger_sim_timing") {
    clock_pub_ = create_publisher<Clock>("/clock", 4);
    joint_pub_ = create_publisher<Joints>("/joint_states", 4);
    auto qos = rclcpp::SensorDataQoS().keep_last(4);
    clock_sub_ = create_subscription<Clock>("/sim/source_clock", qos,
      [this](Clock::ConstSharedPtr c) {
        if (due(rclcpp::Time(c->clock).nanoseconds(), prev_clock_, 10000000))
          clock_pub_->publish(*c);
      });
    joint_sub_ = create_subscription<Joints>("/sim/source_joints", qos,
      [this](Joints::ConstSharedPtr j) {
        if (due(rclcpp::Time(j->header.stamp).nanoseconds(), prev_joints_, 20000000))
          joint_pub_->publish(*j);
      });
  }
};

int main(int argc, char **argv) {
  auto domain = std::getenv("ROS_DOMAIN_ID");
  auto local = std::getenv("ROS_LOCALHOST_ONLY");
  if (!domain || !local || std::string(domain)!="100" || std::string(local)!="1")
    return 2;
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<SimTiming>());
  rclcpp::shutdown();
}
