#include "ranger_wait_path.hpp"
#include <behaviortree_cpp_v3/bt_factory.h>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>

namespace ranger {
class NavigationReady : public BT::ConditionNode {
  using Report = diagnostic_msgs::msg::DiagnosticArray;
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  Report::ConstSharedPtr report_;
  rclcpp::Subscription<Report>::SharedPtr sub_;
 public:
  NavigationReady(const std::string &name, const BT::NodeConfiguration &conf)
      : BT::ConditionNode(name, conf) {
    node_ = conf.blackboard->get<rclcpp::Node::SharedPtr>("node");
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    sub_ = node_->create_subscription<Report>("/ranger/navigation_check", rclcpp::QoS(1),
        [this](Report::ConstSharedPtr r){report_ = r;}, options);
  }
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override {
    executor_.spin_some();
    std::string reason = "no fresh navigation_check report";
    if (report_ && report_->status.size() == 1) {
      double age = (node_->now() - rclcpp::Time(report_->header.stamp)).seconds();
      if (age >= -0.05 && age < 0.6) {
        const auto &s = report_->status.front();
        if (s.level == 0 && s.name == "ranger/preflight") return BT::NodeStatus::SUCCESS;
        reason = s.message;
      }
    }
    RCLCPP_ERROR(node_->get_logger(), "Navigation blocked: %s", reason.c_str());
    return BT::NodeStatus::FAILURE;
  }
};
}
namespace ranger { void register_follow(BT::BehaviorTreeFactory &); }
BT_REGISTER_NODES(factory) {
  ranger::register_follow(factory);
  factory.registerNodeType<ranger::NavigationReady>("RangerNavigationReady");
  factory.registerNodeType<ranger::WaitPath>("RangerWaitPath");
}
