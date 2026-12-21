#include "return_support.hpp"
#include <limits>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace ranger {
class ObstacleScan : public rclcpp::Node {
  using Scan = sensor_msgs::msg::LaserScan;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  ReturnSupport evidence_;
  int64_t last_ns_{0};
  rclcpp::Publisher<Scan>::SharedPtr out_;
  rclcpp::Subscription<Scan>::SharedPtr sub_;
public:
  ObstacleScan(): Node("ranger_obstacle_scan"), tf_(get_clock()), listener_(tf_) {
    out_=create_publisher<Scan>("/scan_obstacles",rclcpp::SensorDataQoS());
    sub_=create_subscription<Scan>("/scan",rclcpp::SensorDataQoS().keep_last(2),
        [this](Scan::ConstSharedPtr m){onScan(*m);});
  }
private:
  void onScan(const Scan &s) {
    const rclcpp::Time t(s.header.stamp);
    const double age=(now()-t).seconds();
    if (s.ranges.empty() || s.header.frame_id.empty() || t.nanoseconds()<=last_ns_ ||
        age<-.10 || age>.55 || !std::isfinite(s.angle_increment) || s.angle_increment==0) return;
    geometry_msgs::msg::Transform a;
    try {
      a=tf_.lookupTransform("odom",s.header.frame_id,t,rclcpp::Duration::from_seconds(.060)).transform;
    } catch (const tf2::TransformException &e) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Scan TF unavailable: %s",e.what());
      return; // Never publish an empty or restamped substitute.
    }
    const auto &q=a.rotation;
    const double yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
    std::vector<ReturnPoint> pts;
    pts.reserve(s.ranges.size());
    Scan result=s;
    // A 1.35 m lidar horizon includes the 0.60 m path, 0.46 m radius
    // and 0.2037 m mounting offset. Include a margin for neighbours.
    constexpr double horizon=1.35;
    for (std::size_t i=0;i<s.ranges.size();++i) {
      const double r=s.ranges[i];
      if (!std::isfinite(r) || r<s.range_min || r>s.range_max || r>horizon+.15) continue;
      const double theta=yaw+s.angle_min+i*s.angle_increment;
      pts.push_back({a.translation.x+r*std::cos(theta),a.translation.y+r*std::sin(theta),i});
      // Unknown beam, not a free-space ray. Never clear beyond a discarded speck.
      if (r<=horizon) result.ranges[i]=std::numeric_limits<float>::quiet_NaN();
    }
    last_ns_=t.nanoseconds();
    for (const auto &p : evidence_.filter(std::move(pts),last_ns_))
      result.ranges[p.beam]=s.ranges[p.beam];
    out_->publish(result);
  }
};
}
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<ranger::ObstacleScan>());
  rclcpp::shutdown();
  return 0;
}
