// Private compatibility boundary. The two public Ouster topics keep the
// hardware layout. No changes to FAST-LIO or /ouster/points.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <algorithm>
#include <cstring>

using Cloud=sensor_msgs::msg::PointCloud2;
using Imu=sensor_msgs::msg::Imu;
using Field=sensor_msgs::msg::PointField;

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("os1_fastlio");
  const bool rev8=node->declare_parameter("os1_rev8", false);
  rclcpp::SensorDataQoS cloudQos, imuQos;
  imuQos.keep_last(100);
  if (rev8) {
    cloudQos.reliable().keep_last(8);
    imuQos.reliable().keep_last(1024);
  }
  auto points=node->create_publisher<Cloud>("/sim/ouster/fastlio",cloudQos);
  auto imu=node->create_publisher<Imu>("/sim/ouster/imu_fastlio",rev8 ? 1024 : 50);
  auto imuSub=node->create_subscription<Imu>("/ouster/imu",imuQos,
      [imu](Imu::UniquePtr msg){imu->publish(std::move(msg));});
  auto sub=node->create_subscription<Cloud>("/ouster/points_filtered",cloudQos,
    [points](Cloud::UniquePtr msg) {
      if (msg->is_bigendian || msg->point_step!=48 || msg->width!=1024 || msg->height!=128 ||
          msg->row_step!=49152 || msg->data.size()!=128*49152) return;
      auto ring=std::find_if(msg->fields.begin(),msg->fields.end(),[](auto &f){return f.name=="ring";});
      auto time=std::find_if(msg->fields.begin(),msg->fields.end(),[](auto &f){return f.name=="t";});
      if (ring==msg->fields.end() || ring->offset!=26 || ring->datatype!=Field::UINT16 ||
          time==msg->fields.end() || time->offset!=20 || time->datatype!=Field::UINT32) return;
      // The ring is in [0,127]. The low byte at offset 26 is sufficient.
      ring->datatype=Field::UINT8;
      // Restore acquisition order within each ring. FAST-LIO estimates the
      // scan duration from the last point, not the last destaggered pixel.
      for (unsigned r=0;r<128;++r) {
        auto row=msg->data.begin()+r*msg->row_step;
        uint32_t first;
        std::memcpy(&first,&row[20],4);
        unsigned index=(1024-((uint64_t(first)*1024+50000000)/100000000)%1024)%1024;
        std::rotate(row,row+index*48,row+msg->row_step);
      }
      points->publish(std::move(msg));
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
