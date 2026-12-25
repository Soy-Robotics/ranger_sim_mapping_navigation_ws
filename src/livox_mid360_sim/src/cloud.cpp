#include <rclcpp/rclcpp.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
using Raw = livox_ros_driver2::msg::CustomMsg;
using Cloud = sensor_msgs::msg::PointCloud2;

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node=std::make_shared<rclcpp::Node>("livox_nav_cloud");
  auto pub=node->create_publisher<Cloud>("/livox/points_filtered", rclcpp::SensorDataQoS());
  auto sub=node->create_subscription<Raw>("/livox/lidar",rclcpp::SensorDataQoS(),
    [pub](Raw::ConstSharedPtr msg) {
      if (msg->points.empty() || msg->point_num != msg->points.size()) return;
      Cloud cloud;
      cloud.header=msg->header;
      cloud.height=1;
      cloud.is_dense=true;
      sensor_msgs::PointCloud2Modifier modifier(cloud);
      modifier.setPointCloud2FieldsByString(1, "xyz");
      modifier.resize(msg->points.size());
      sensor_msgs::PointCloud2Iterator<float> x(cloud,"x"), y(cloud,"y"), z(cloud,"z");
      for (const auto &p:msg->points) {
        *x=p.x; *y=p.y; *z=p.z;
        ++x; ++y; ++z;
      }
      pub->publish(cloud);
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
