// Targeted FollowPath requests. Know the UUID before sending, including
// during the interval where a SendGoal response may be lost or delayed.
#include <algorithm>
#include <chrono>
#include <random>
#include <set>
#include <string>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <action_msgs/msg/goal_status_array.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>

namespace ranger {
class FollowPath : public BT::StatefulActionNode {
  using Send=nav2_msgs::action::FollowPath::Impl::SendGoalService;
  using Cancel=action_msgs::srv::CancelGoal;
  using Report=action_msgs::msg::GoalStatusArray;
  using Status=BT::NodeStatus;
  using Path=nav_msgs::msg::Path;
  using ID=std::array<uint8_t,16>;
  using Clock=std::chrono::steady_clock;
  using Time=Clock::time_point;
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Client<Send>::SharedPtr send_;
  rclcpp::Client<Cancel>::SharedPtr cancel_;
  rclcpp::Subscription<Report>::SharedPtr status_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr health_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lease_;
  std::set<ID> owned_;
  ID current_{};
  Path path_;
  int timeout_ms_{1000}, terminal_{0};
  Time sent_{}, beat_{}, begin_{};
  int64_t health_ns_{0}, request_{0};
  bool pending_{false}, accepted_{false}, seen_{false}, started_{false};
  std::random_device random_;
  static std::string key(const ID &id) {
    static const char hex[]="0123456789abcdef";
    std::string s;
    for (auto c:id) {s+=hex[c>>4]; s+=hex[c&15];}
    return s;
  }
  void pulse(const ID &id, char sign) {
    std_msgs::msg::String m;
    m.data=sign+key(id);
    lease_->publish(m);
  }
  void enable(bool value) {config().blackboard->set("ranger_follow_confirmed",value);}
  void cleanup() {
    enable(false);
    if (pending_) send_->remove_pending_request(request_);
    pending_=false;
    for (const auto &id:owned_) {
      pulse(id,'-');
      // No cancel-all: a late cleanup must never cancel a later mission.
      auto req=std::make_shared<Cancel::Request>();
      req->goal_info.goal_id.uuid=id;
      try {
        auto f=cancel_->async_send_request(req);
        cancel_->remove_pending_request(f);
      } catch (const std::exception &e) {
        RCLCPP_ERROR(node_->get_logger(),"FollowPath cancellation: %s",e.what());
      }
    }
    owned_.clear();
    started_=accepted_=seen_=false;
    terminal_=0;
    path_=Path{};
  }
  Status fail(const char *reason) {
    RCLCPP_ERROR(node_->get_logger(),"RangerFollowPath %s: %s", key(current_).c_str(),reason);
    cleanup();
    return Status::FAILURE;
  }
  void report(const Report &msg) {
    for (const auto &s:msg.status_list) {
      const auto &id=s.goal_info.goal_id.uuid;
      if (!owned_.count(id)) continue;
      if (id==current_) {
        if (s.status==1 || s.status==2) seen_=true;
        if (s.status>=4) terminal_=s.status;
      }
      if (s.status>=4) owned_.erase(id);
    }
  }
  void dispatch(const Path &path) {
    auto req=std::make_shared<Send::Request>();
    req->goal.path=path;
#ifdef RANGER_GAZEBO_BT
    // A fixed map goal must use the current map->odom transform, just
    // like DWB. Navfn stamps each pose at planning time. Preserve the
    // route, its header, and all sensor timestamps.
    if (path.header.frame_id == "map" && !path.poses.empty()) {
      auto &stamp = req->goal.path.poses.back().header.stamp;
      stamp.sec = 0;
      stamp.nanosec = 0;
    }
#endif
    req->goal.controller_id="FollowPath";
    req->goal.goal_checker_id="general_goal_checker";
    ID id{0x52,0x47,0x46,0x50,0x01,0xa5};
    for (size_t i=6;i<id.size();++i) id[i]=static_cast<uint8_t>(random_());
    req->goal_id.uuid=id;
    current_=id; owned_.insert(id);
    path_=path;
    enable(false);
    accepted_=seen_=false;
    terminal_=0;
    pulse(id,'+');
    sent_=beat_=Clock::now();
    started_=true;
    auto f=send_->async_send_request(req,[this,id](rclcpp::Client<Send>::SharedFuture f) {
      if (id!=current_) return;
      pending_=false;
      accepted_=f.get()->accepted;
    });
    request_=f.request_id;
    pending_=true;
    RCLCPP_INFO(node_->get_logger(),"FollowPath sent %s (%zu poses)",key(id).c_str(),path.poses.size());
  }
  Status step() {
    using namespace std::chrono;
    try {
      executor_.spin_some();
      auto now=Clock::now();
      if (terminal_==4) {
        cleanup();
        return Status::SUCCESS;
      }
      if (terminal_) return fail("controller canceled or aborted");
      const auto age=node_->now().nanoseconds()-health_ns_;
      if (!health_ns_ || age< -100000000LL || age>650000000LL ||
          !send_->service_is_ready() || !cancel_->service_is_ready()) {
        if (!started_ && now-begin_<milliseconds(timeout_ms_)) return Status::RUNNING;
        return fail("controller or goal guard unavailable");
      }
      if (started_ && now-beat_>=milliseconds(100)) {
        pulse(current_,'+'); beat_=now;
      }
      if (started_ && (pending_ || !seen_ || !accepted_)) {
        if (!pending_ && !accepted_) return fail("request rejected");
        if (now-sent_>=milliseconds(timeout_ms_)) return fail("confirmation timeout");
        return Status::RUNNING;
      }
      Path desired;
      if (!getInput("path",desired) || desired.poses.empty()) return fail("empty path");
      if (!started_ || desired!=path_) {
        dispatch(desired);
        return Status::RUNNING;
      }
      enable(true);
      return Status::RUNNING;
    } catch (const std::exception &e) {
      return fail(e.what());
    }
  }
public:
  FollowPath(const std::string &name,const BT::NodeConfiguration &conf)
    : BT::StatefulActionNode(name,conf) {
    node_=conf.blackboard->get<rclcpp::Node::SharedPtr>("node");
    group_=node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    executor_.add_callback_group(group_,node_->get_node_base_interface());
    send_=node_->create_client<Send>("/follow_path/_action/send_goal",rmw_qos_profile_services_default,group_);
    cancel_=node_->create_client<Cancel>("/follow_path/_action/cancel_goal",rmw_qos_profile_services_default,group_);
    lease_=node_->create_publisher<std_msgs::msg::String>("/ranger/follow_lease",20);
    rclcpp::SubscriptionOptions opts;
    opts.callback_group=group_;
    status_=node_->create_subscription<Report>("/follow_path/_action/status",
       rclcpp::QoS(20).transient_local(),[this](Report::ConstSharedPtr m){report(*m);},opts);
    health_=node_->create_subscription<std_msgs::msg::Header>("/ranger/follow_guard",
       rclcpp::QoS(1),[this](std_msgs::msg::Header::ConstSharedPtr h){
         health_ns_=rclcpp::Time(h->stamp).nanoseconds();},opts);
  }
  static BT::PortsList providedPorts() {
    return {BT::InputPort<Path>("path"),BT::InputPort<int>("server_timeout",1000,"Acceptance deadline in ms")};
  }
  Status onStart() override {
    begin_=Clock::now();
    enable(false);
    if (!getInput("server_timeout",timeout_ms_) || timeout_ms_<=0) return fail("invalid deadline");
    return step();
  }
  Status onRunning() override {return step();}
  void onHalted() override {cleanup();}
};
void register_follow(BT::BehaviorTreeFactory &factory) {
  factory.registerNodeType<FollowPath>("RangerFollowPath");
}
}
