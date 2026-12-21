#pragma once
#include "route_change.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <behaviortree_cpp_v3/control_node.h>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>

namespace ranger
{
// Children: planner writing {candidate}, FollowPath consuming {path}.
// Keep the parent Navigate action alive while cancelling only FollowPath.
// Only a fresh smoother command on a running, unobstructed tick is relayed.
class WaitPath : public BT::ControlNode
{
  using Status = BT::NodeStatus;
  using Path = nav_msgs::msg::Path;
  using Pose = geometry_msgs::msg::PoseStamped;
  using Grid = nav_msgs::msg::OccupancyGrid;
  using Scan = sensor_msgs::msg::LaserScan;
  using Twist = geometry_msgs::msg::Twist;
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  struct Point {double x, y;};
  struct Frame {
    double x, y, yaw;
    explicit Frame(const geometry_msgs::msg::Transform & t)
    {
      const auto & q = t.rotation;
      yaw = std::atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z));
      x = t.translation.x;
      y = t.translation.y;
    }
    Point apply(Point p) const {
      return {x+std::cos(yaw)*p.x-std::sin(yaw)*p.y,
              y+std::sin(yaw)*p.x+std::cos(yaw)*p.y};
    }
  };
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Subscription<Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<Twist>::SharedPtr out_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_;
  Scan::ConstSharedPtr scan_;
  Twist::ConstSharedPtr cmd_;
  std::vector<Point> points_;
  Point base_{}, start_{}, odom_{};
  rclcpp::Subscription<Grid>::SharedPtr local_sub_, global_sub_;
  Grid::ConstSharedPtr local_, global_;
  bool turn_hold_{false}, checking_turn_{false};
  // The upper enclosure corner is 0.488 m from the nominal pivot.
  static constexpr double pivot_radius = 0.52;
  double heading_{}, cap_{}, priority_{}, timeout_{}, clearance_{}, reach_{}, radius_{};
  int64_t scan_ns_{0}, clear_ns_{0};
  Time aligned_{}, missing_{}, now_{}, wait_{}, next_plan_{}, clear_{}, crawl_{}, begin_{}, last_send_{};
  bool waiting_{false}, planning_{false}, following_{false}, multi_{false}, detour_{false};
  Path route_, frozen_, option_, checked_;
  Pose goal_;
  std::string phase_;
  double since(Time t) const {return std::chrono::duration<double>(now_-t).count();}
  static double dist(Point a, Point b) {return std::hypot(a.x-b.x, a.y-b.y);}
  static Point xy(const Pose & p) {return {p.pose.position.x, p.pose.position.y};}

  void state(const std::string & value)
  {
    if (phase_ == value && since(last_send_) < 0.2) return;
    if (phase_ != value) RCLCPP_INFO(node_->get_logger(), "Ranger path: %s", value.c_str());
    phase_ = value;
    last_send_ = now_;
    std_msgs::msg::String msg;
    msg.data = value;
    state_->publish(msg);
  }
  void stop()
  {
    cmd_.reset();
    out_->publish(Twist{});
  }
  void reset()
  {
    stop();
    haltChildren();
    waiting_ = planning_ = following_ = detour_ = false;
    turn_hold_ = checking_turn_ = false;
    missing_ = clear_ = crawl_ = wait_ = next_plan_ = begin_ = Time{};
    route_ = frozen_ = option_ = checked_ = Path{};
    goal_ = Pose{};
  }
  Status finish(Status result, const std::string & why)
  {
    reset();
    state(why);
    return result;
  }
  bool snapshot()
  {
    if (!scan_) return false;
    try {
      const auto zero = tf2::TimePointZero;
      Frame map(tf_->lookupTransform("map","odom",zero).transform);
      Frame body(tf_->lookupTransform("odom","base_footprint",zero).transform);
      odom_ = {body.x,body.y};
      base_ = map.apply(odom_);
      heading_ = body.yaw+map.yaw;
      const auto & s = *scan_;
      const rclcpp::Time stamp(s.header.stamp);
      const auto ns = stamp.nanoseconds();
      if (!s.ranges.empty() && ns > scan_ns_ && ns > 0 && (node_->now()-stamp).seconds() >= -0.1) {
        Frame lidar(tf_->lookupTransform("odom",s.header.frame_id,stamp).transform);
        std::vector<Point> pts;
        pts.reserve(s.ranges.size());
        for (size_t i=0; i<s.ranges.size(); ++i) {
          const double r = s.ranges[i];
          if (!std::isfinite(r) || r < s.range_min || r > s.range_max || r > 3.) continue;
          const double a = s.angle_min+i*s.angle_increment;
          pts.push_back(map.apply(lidar.apply({r*std::cos(a),r*std::sin(a)})));
        }
        points_.swap(pts);
        // A gap cannot count towards continuous clearance.
        if (ns-scan_ns_>300000000) clear_=Time{};
        scan_ns_ = ns;
        aligned_=now_;
      }
    } catch (const tf2::TransformException &) {
      // Use the last stamp-aligned sample only within its bounded freshness window.
    }
    const double age = (node_->now().nanoseconds()-scan_ns_)*1e-9;
#ifdef RANGER_GAZEBO_BT
    // In simulation evaluate the 250 ms budget against the timestamp of
    // the measured scan. A stalled clock cannot extend freshness indefinitely.
    if (node_->get_clock()->ros_time_is_active())
      return scan_ns_ && age >= -0.1 && age <= 0.25 && since(aligned_) <= 0.55;
#endif
    return scan_ns_ && age >= -0.1 && age <= 0.55 && since(aligned_) <= 0.25;
  }

  // Intersect measured returns with the swept circle along the next part
  // of the route. This works for lateral travel and does not assume base +X.
  bool segment(Point a, Point b) const
  {
    const double x=b.x-a.x, y=b.y-a.y, size=x*x+y*y;
    for (const auto & p : points_) {
      const double u = size > 1e-9 ?
        std::clamp(((p.x-a.x)*x+(p.y-a.y)*y)/size,0.,1.) : 0.;
      const double dx=p.x-a.x-u*x, dy=p.y-a.y-u*y;
      if (dx*dx+dy*dy <= radius_*radius_) return true;
    }
    return false;
  }
  bool blocked(const Path & path) const
  {
    if (path.poses.empty()) return true;
    auto it=std::min_element(path.poses.begin(),path.poses.end(),
      [&](const Pose & a,const Pose & b){return dist(xy(a),base_)<dist(xy(b),base_);});
    Point a=base_;
    double left=reach_;
    for (; it!=path.poses.end() && left>0.; ++it) {
      Point b=xy(*it);
      double len=dist(a,b);
      if (len>left) b={a.x+(b.x-a.x)*left/len,a.y+(b.y-a.y)*left/len};
      if (segment(a,b)) return true;
      left-=len;
      a=b;
    }
    return false;
  }
  Path straight(Point end) const
  {
    Path p;
    p.header.frame_id="map";
    for (auto pt : {base_,end}) {
      Pose m;
      m.pose.position.x=pt.x;
      m.pose.position.y=pt.y;
      p.poses.push_back(m);
    }
    return p;
  }
  bool grid_clear(const Grid::ConstSharedPtr & g, const char * frame, Point c) const
  {
    if (!g || g->header.frame_id!=frame) return false;
    const double age=(node_->now()-rclcpp::Time(g->header.stamp)).seconds();
    const auto & m=g->info;
    const double r=m.resolution;
    // Both Nav2 costmaps publish complete, axis-aligned grids at 1 Hz.
    if (age<-.1 || age>2.0 || !(r>=.001 && r<=1.) ||
        g->data.size()!=size_t(m.width)*m.height ||
        std::abs(m.origin.orientation.w)<.999999) return false;
    const double x=(c.x-m.origin.position.x)/r, y=(c.y-m.origin.position.y)/r;
    const double d=std::max(radius_,pivot_radius)/r;
    if (!(x>d && y>d && x+d<m.width && y+d<m.height)) return false;
    // Check the nearest edge of each occupied cell. Inflation has already
    // accounted for robot size, so do not expand inflated cells a second time.
    for (int j=int(y-d); j<=int(y+d); ++j) {
      for (int i=int(x-d); i<=int(x+d); ++i) {
        const auto value=g->data[size_t(j)*m.width+i];
        if (value>=0 && value<100) continue;
        const auto dx=std::max(0.,std::abs(x-i-.5)-.5);
        const auto dy=std::max(0.,std::abs(y-j-.5)-.5);
        if (dx*dx+dy*dy<=d*d) return false;
      }
    }
    return true;
  }
  bool pivot_clear() const
  {
    for (const auto & pt : points_)
      if (dist(base_,pt)<=std::max(radius_,pivot_radius)) return false;
    return grid_clear(local_,"odom",odom_) && grid_clear(global_,"map",base_);
  }
  bool rearward(const Path & p) const
  {
    // Match the motion critic's lookahead. Bearing selects a clearance
    // check only. It is never permission to command negative body X.
    Point q=xy(p.poses.back());
    if (dist(base_,q)>.35) {
      for (const auto & pose : p.poses) {
        q=xy(pose);
        if (dist(q,base_)>=.65) break;
      }
    }
    return (q.x-base_.x)*std::cos(heading_)+(q.y-base_.y)*std::sin(heading_)<0.;
  }
  void hold(const Path & p, bool turn=false)
  {
    stop();
    if (!waiting_) {
      // Do not restart the timeout for a failed attempt to leave the same obstruction.
      if (wait_==Time{} || dist(base_,start_)>0.20) {
        wait_=now_;
        start_=base_;
      }
      turn_hold_=turn;
      frozen_=p;
      waiting_=true;
      following_=planning_=detour_=false;
      clear_=crawl_=next_plan_=Time{};
      option_=Path{};
      haltChildren();
      state("WAIT_BLOCKED");
    }
  }

  // A completed planner invocation gets a new request on the next scheduled tick.
  Status plan()
  {
    auto s=children_nodes_[0]->executeTick();
    planning_=s==Status::RUNNING;
    if (planning_) return s;
    Path tmp;
    if (s==Status::SUCCESS) config().blackboard->get("candidate",tmp);
    haltChild(0);
    next_plan_=now_+std::chrono::seconds(1);
    option_=Path{};
    if (tmp.poses.empty() || tmp.header.frame_id!="map" ||
        dist(xy(tmp.poses.back()),xy(goal_)) > 0.001) return Status::FAILURE;
    option_=std::move(tmp);
    return Status::SUCCESS;
  }
  void adopt()
  {
    route_=option_;
    config().blackboard->set("path",route_);
  }
  Status waitTick()
  {
    stop();
    if (since(wait_)>=timeout_) return finish(Status::FAILURE,"BLOCK_TIMEOUT");
    const bool obstructed=blocked(frozen_);
    if (obstructed && since(wait_)<priority_) {
      clear_=Time{};
      state("WAIT_BLOCKED");
      return Status::RUNNING;
    }
    // Poll the planner without ever sending a trial path to the chassis.
    if (planning_ || now_>=next_plan_) {
      const auto s=plan();
      if (s==Status::FAILURE) {
        clear_=Time{};
        state("WAIT_NO_ROUTE");
        return Status::RUNNING;
      }
    }
    if (planning_ && option_.poses.empty() && phase_=="WAIT_NO_ROUTE")
      return Status::RUNNING;
    if (option_.poses.empty() || blocked(option_)) {
      clear_=Time{};
      state(obstructed ? "WAIT_DETOUR" : "WAIT_ROUTE");
      return Status::RUNNING;
    }
    const bool turning=turn_hold_ || rearward(option_);
    if (turning && !pivot_clear()) {
      clear_=Time{};
      state("WAIT_TURN_CLEARANCE");
      return Status::RUNNING;
    }
    if (clear_==Time{} || detour_!=obstructed || checking_turn_!=turning ||
        route_changed(checked_,option_)) {
      checking_turn_=turning;
      checked_=option_;
      clear_=now_;
      clear_ns_=scan_ns_;
      detour_=obstructed;
    }
    state(obstructed ? "CHECK_DETOUR" : "CHECK_CLEAR");
    if (planning_ || since(clear_)<clearance_ ||
        (scan_ns_-clear_ns_)*1e-9<clearance_) return Status::RUNNING;
    adopt();
    waiting_=false;
    // Start the ramp from the actual stopped position, excluding braking drift.
    start_=base_;
    crawl_=Time{};
    state(detour_ ? "RESUME_DETOUR" : "RESUME_CLEAR");
    return Status::RUNNING;
  }
  Status drive()
  {
    if (wait_!=Time{} && dist(base_,start_)>0.20) {
      wait_=Time{};
      detour_=false;
    }
    if (route_.poses.empty() || planning_ || now_>=next_plan_) {
      Status s=plan();
      if (s==Status::FAILURE) {
        // The global costmap can see the blockage before the local controller.
        if (route_.poses.empty() && !blocked(straight(xy(goal_))))
          return finish(Status::FAILURE,"NO_INITIAL_PATH");
        hold(route_.poses.empty() ? straight(xy(goal_)) : route_);
        return Status::RUNNING;
      }
      if (s==Status::SUCCESS && route_changed(route_,option_)) adopt();
      if (route_.poses.empty()) {
        stop();
        state("PLANNING");
        return Status::RUNNING;
      }
    }
    if (blocked(route_)) {
      hold(route_);
      return Status::RUNNING;
    }
    const bool was_following=following_;
    const auto s=children_nodes_[1]->executeTick();
    if (s==Status::SUCCESS) return finish(s,"ARRIVED");
    if (s==Status::FAILURE) {
      // Keep progress and controller failure checks intact on a clear path.
      return finish(s,"FOLLOW_FAILED");
    }
    following_=true;
    bool confirmed=false;
    if (!config().blackboard->get("ranger_follow_confirmed",confirmed) || !confirmed) {
      stop();
      state("FOLLOW_PENDING");
      return Status::RUNNING;
    }
    if (!was_following) cmd_.reset();
    if (cmd_) {
      auto v=*cmd_;
      const double speed=std::hypot(v.linear.x,v.linear.y);
      if (!std::isfinite(speed) || !std::isfinite(v.angular.z)) return finish(Status::FAILURE,"INVALID_CMD");
      if (v.linear.x<0.) return finish(Status::FAILURE,"REVERSE_DENIED");
      // Reject residual mixed commands during a smoother mode transition.
      if (v.angular.z!=0. && speed>0.) {
        stop();
        state("STOP_MODE_SWITCH");
        return Status::RUNNING;
      }
      // Check every commanded turn, including mid-route and terminal yaw.
      if (v.angular.z!=0. && !pivot_clear()) {
        hold(route_,true);
        return Status::RUNNING;
      }
      if (speed>1e-5) {
        // Check the actual parallel-steering vector as well as the reference path.
        const double a=heading_+std::atan2(v.linear.y,v.linear.x);
        const auto length=std::min(reach_,dist(base_,xy(goal_)));
        Point end{base_.x+length*std::cos(a),base_.y+length*std::sin(a)};
        if (segment(base_,end)) {
          hold(straight(end));
          return Status::RUNNING;
        }
        if (wait_!=Time{} && crawl_==Time{} && dist(base_,start_)>0.015) crawl_=now_;
        if (wait_!=Time{} || crawl_!=Time{}) {
          const auto limit=cap_+0.4*(crawl_==Time{} ? 0. : std::max(0.,since(crawl_)-1.));
          const auto factor=std::min(1.,limit/speed);
          v.linear.x*=factor;
          v.linear.y*=factor;
          if (limit>=0.5 && wait_==Time{}) crawl_=Time{};
        }
      }
      out_->publish(v);
    }
    state(wait_!=Time{} || crawl_!=Time{} ? "SLOW_START" : "FOLLOWING");
    return Status::RUNNING;
  }

public:
  WaitPath(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::ControlNode(name,conf)
  {
    node_=conf.blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_=conf.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    group_=node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    exec_.add_callback_group(group_,node_->get_node_base_interface());
    rclcpp::SubscriptionOptions opts;
    opts.callback_group=group_;
    scan_sub_=node_->create_subscription<Scan>("/scan_obstacles",rclcpp::SensorDataQoS().keep_last(1),
      [this](Scan::ConstSharedPtr m){scan_=m;},opts);
    const auto grids=rclcpp::QoS(1).transient_local().reliable();
    local_sub_=node_->create_subscription<Grid>("/local_costmap/costmap",grids,
      [this](Grid::ConstSharedPtr m){local_=m;},opts);
    global_sub_=node_->create_subscription<Grid>("/global_costmap/costmap",grids,
      [this](Grid::ConstSharedPtr m){global_=m;},opts);
    cmd_sub_=node_->create_subscription<Twist>("/cmd_vel",1,
      [this](Twist::ConstSharedPtr m){cmd_=m;},opts);
    state_=node_->create_publisher<std_msgs::msg::String>("/ranger/obstacle_wait",10);
    out_=node_->create_publisher<Twist>("/ranger/guarded_cmd_vel",1);
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<bool>("multi",false,"Waypoints"),
      BT::InputPort<double>("wait_first",10.,"Before detour"),
      BT::InputPort<double>("clear_time",1.,"Fresh unobstructed scans"),
      BT::InputPort<double>("max_wait",60.,"Total blocked time"),
      BT::InputPort<double>("restart_speed",0.10,"Translation limit"),
      BT::InputPort<double>("radius",0.46,"Swept radius"),
      BT::InputPort<double>("ahead",0.60,"Local path horizon")};
  }
  Status tick() override
  {
    now_=Clock::now();
    if (begin_==Time{}) {
      if (childrenCount()!=2 || !getInput("multi",multi_) ||
          !getInput("wait_first",priority_) || !getInput("max_wait",timeout_) ||
          !getInput("clear_time",clearance_) || !getInput("restart_speed",cap_) ||
          !getInput("radius",radius_) || !getInput("ahead",reach_) ||
          !(priority_>0. && timeout_>priority_ && clearance_>0. &&
            cap_>0. && cap_<=0.1 && reach_>0. && radius_>=0.45))
        return finish(Status::FAILURE,"CONFIG_ERROR");
      begin_=now_;
    }
    Pose goal;
    if (multi_) {
      std::vector<Pose> goals;
      if (!config().blackboard->get("goals",goals) || goals.empty())
        return finish(Status::FAILURE,"NO_GOALS");
      goal=goals.back();
    } else if (!config().blackboard->get("goal",goal)) {
      return finish(Status::FAILURE,"NO_GOAL");
    }
    if (goal.header.frame_id!="map") return finish(Status::FAILURE,"GOAL_FRAME");
    if (!goal_.header.frame_id.empty() && goal_!=goal) {
      reset();
      begin_=now_;
    }
    goal_=goal;
    cmd_.reset();
    exec_.spin_some();
    if (!snapshot()) {
      stop();
      clear_=Time{};
      if (waiting_ && since(wait_)>=timeout_) return finish(Status::FAILURE,"BLOCK_TIMEOUT");
      if (missing_==Time{}) missing_=now_;
      state("STOP_SCAN_TF");
      if (since(missing_)>(scan_ns_ ? 0.35 : 0.65)) return finish(Status::FAILURE,"NO_FRESH_SCAN_TF");
      return Status::RUNNING;
    }
    missing_=Time{};
    if (waiting_) return waitTick();
    // Check the old path BEFORE a new plan can steer around a new obstruction.
    if (!route_.poses.empty() && blocked(route_)) {
      hold(route_);
      return Status::RUNNING;
    }
    return drive();
  }

  void halt() override
  {
    const bool active=begin_!=Time{};
    if (active) {
      reset();
      state("HALTED");
    }
    BT::ControlNode::halt();
  }
};
}  // namespace ranger
