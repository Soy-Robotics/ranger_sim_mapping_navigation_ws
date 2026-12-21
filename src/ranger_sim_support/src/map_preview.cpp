// Display only. FAST-LIO keeps the original cloud and PCD save path.
#include <cmath>
#include <cstdlib>
#include <string>
#include <unordered_set>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

class MapPreview : public rclcpp::Node {
  using Cloud = sensor_msgs::msg::PointCloud2;
  std::unordered_set<uint64_t> cells_;
  Cloud cloud_;
  int64_t prev_ = -1, sent_ = -1;
  rclcpp::Publisher<Cloud>::SharedPtr pub_;
  rclcpp::Subscription<Cloud>::SharedPtr sub_;

  void add(const Cloud &input) {
    if (input.header.frame_id != "camera_init" || input.data.empty()) return;
    const auto t = rclcpp::Time(input.header.stamp).nanoseconds();
    if (t < prev_) {
      cells_.clear();
      sensor_msgs::PointCloud2Modifier(cloud_).resize(0);
      sent_ = -1;
    }
    prev_ = t;
    // One actual return per 8 cm display voxel. Hide the ground plane.
    sensor_msgs::PointCloud2ConstIterator<float> x(input,"x"), y(input,"y"), z(input,"z");
    for (; x != x.end() && cells_.size() < 240000; ++x, ++y, ++z) {
      if (!(std::abs(*x) < 500 && std::abs(*y) < 500 && *z > -.56 && *z < 4)) continue;
      auto cell = [](float a) {return uint64_t(std::floor(a / .08) + 8192);};
      const auto key = (cell(*x)<<28) | (cell(*y)<<14) | cell(*z);
      if (!cells_.insert(key).second) continue;
      const float xyz[] = {*x,*y,*z};
      auto data = reinterpret_cast<const uint8_t *>(xyz);
      cloud_.data.insert(cloud_.data.end(), data, data + sizeof(xyz));
    }
    if (cells_.empty() || (sent_ >= 0 && t - sent_ < 500000000)) return;
    sent_ = t;
    cloud_.header = input.header;
    cloud_.width = cells_.size();
    cloud_.row_step = cloud_.width * cloud_.point_step;
    pub_->publish(cloud_);
  }

 public:
  MapPreview() : Node("ranger_map_preview") {
    cloud_.height = 1;
    using Field = sensor_msgs::msg::PointField;
    sensor_msgs::PointCloud2Modifier(cloud_).setPointCloud2Fields(
        3, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32, "z", 1, Field::FLOAT32);
    pub_ = create_publisher<Cloud>("/sim/map_preview", 1);
    sub_ = create_subscription<Cloud>("/cloud_registered", rclcpp::SensorDataQoS().keep_last(2),
      [this](Cloud::ConstSharedPtr msg) {add(*msg);});
  }
};

int main(int argc, char **argv) {
  auto domain = std::getenv("ROS_DOMAIN_ID");
  auto local = std::getenv("ROS_LOCALHOST_ONLY");
  if (!domain || !local || std::string(domain)!="100" || std::string(local)!="1")
    return 2;
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<MapPreview>());
  rclcpp::shutdown();
}
