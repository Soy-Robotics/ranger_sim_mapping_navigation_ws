#include <algorithm>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <limits>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
class SimCloudFields : public rclcpp::Node {
public:
  SimCloudFields() : Node("sim_ouster_cloud_fields") {
    input_ = declare_parameter<std::string>("input_topic", "/ouster/points");
    output_ = declare_parameter<std::string>("output_topic", "/sim/ouster/points");
    frame_ = declare_parameter<std::string>("frame_id", "os_lidar");
    scan_period_ = declare_parameter<double>("scan_period", 0.1);
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(input_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {convert(*msg);});
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_, rclcpp::SensorDataQoS());
  }
private:
  static bool has_field(const sensor_msgs::msg::PointCloud2 & c, const std::string & n) {
    return std::any_of(c.fields.begin(), c.fields.end(), [&](const auto & f) {return f.name == n;});
  }
  static sensor_msgs::msg::PointField field(const std::string & n, uint32_t o, uint8_t d) {
    sensor_msgs::msg::PointField f; f.name=n; f.offset=o; f.datatype=d; f.count=1; return f;
  }
  void convert(const sensor_msgs::msg::PointCloud2 & in) {
    if (in.height != 128 || in.width == 0 ||
        in.data.size() < static_cast<size_t>(in.row_step) * in.height) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "Expected organized 128-row OS1-128 cloud; got %u x %u", in.width, in.height);
      return;
    }
    for (const auto * n : {"x","y","z"}) if (!has_field(in,n)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "Gazebo point cloud is missing required field %s", n); return;
    }
    auto out=in; out.header.frame_id=frame_;
    uint32_t next=in.point_step;
    const bool ai=!has_field(in,"intensity"), at=!has_field(in,"t");
    // FAST-LIO's Ouster point type uses uint8_t. Gazebo may supply a wider ring.
    out.fields.erase(std::remove_if(out.fields.begin(), out.fields.end(),
      [](const auto & field) {return field.name == "ring";}), out.fields.end());
    next=(next+3u)&~3u; const uint32_t io=next;
    if (ai) {out.fields.push_back(field("intensity",io,sensor_msgs::msg::PointField::FLOAT32));next+=4;}
    next=(next+1u)&~1u; const uint32_t ro=next;
    out.fields.push_back(field("ring",ro,sensor_msgs::msg::PointField::UINT8)); ++next;
    next=(next+3u)&~3u; const uint32_t to=next;
    if (at) {out.fields.push_back(field("t",to,sensor_msgs::msg::PointField::UINT32));next+=4;}
    next=(next+1u)&~1u; const uint32_t reflectivity_offset=next;
    const bool aref=!has_field(in,"reflectivity");
    if(aref){out.fields.push_back(field("reflectivity",next,sensor_msgs::msg::PointField::UINT16));next+=2;}
    const uint32_t ambient_offset=next; const bool aa=!has_field(in,"ambient");
    if(aa){out.fields.push_back(field("ambient",next,sensor_msgs::msg::PointField::UINT16));next+=2;}
    next=(next+3u)&~3u; const uint32_t range_offset=next; const bool arange=!has_field(in,"range");
    if(arange){out.fields.push_back(field("range",next,sensor_msgs::msg::PointField::UINT32));next+=4;}
    uint32_t intensity_input_offset=0;
    for(const auto &f:in.fields) if(f.name=="intensity") intensity_input_offset=f.offset;
    uint32_t xoff=0,yoff=0,zoff=0;
    for(const auto &f:in.fields){if(f.name=="x")xoff=f.offset;else if(f.name=="y")yoff=f.offset;else if(f.name=="z")zoff=f.offset;}
    out.point_step=next; out.row_step=next*out.width;
    out.data.assign(static_cast<size_t>(out.row_step)*out.height,0);
    for(uint32_t row=0;row<in.height;++row) for(uint32_t col=0;col<in.width;++col) {
      size_t src=static_cast<size_t>(row)*in.row_step+static_cast<size_t>(col)*in.point_step;
      size_t dst=static_cast<size_t>(row)*out.row_step+static_cast<size_t>(col)*out.point_step;
      std::memcpy(out.data.data()+dst,in.data.data()+src,in.point_step);
      // Gazebo sees the rear edge of the CAD enclosure, unlike the real
      // sensor reference scan. Clip only this collision box (+5cm for 1cm Gaussian range
      // tolerance) in the simulated lidar frame. Keep external returns.
      float px, py, pz;
      std::memcpy(&px,in.data.data()+src+xoff,4);
      std::memcpy(&py,in.data.data()+src+yoff,4);
      std::memcpy(&pz,in.data.data()+src+zoff,4);
      const bool enclosure = std::abs(px - 0.1837f) <= 0.4455f && std::abs(py) <= 0.3065f &&
          std::abs(pz + 0.2314f) <= 0.1665f;
      const bool rear_pod = std::abs(px - 0.4307f) <= 0.1265f &&
          std::abs(std::abs(py) - 0.1395f) <= 0.1265f && std::abs(pz + 0.0839f) <= 0.0815f;
      if (enclosure || rear_pod) {
        const float invalid = std::numeric_limits<float>::quiet_NaN();
        for (auto offset : {xoff,yoff,zoff}) {
          std::memcpy(out.data.data()+dst+offset,&invalid,4);
        }
      }
      if(ai){float intensity=0;std::memcpy(out.data.data()+dst+io,&intensity,4);}
      out.data[dst+ro] = static_cast<uint8_t>(row);
      if(at){uint32_t t=static_cast<uint32_t>((static_cast<double>(col)/in.width)*scan_period_*1e9);
        std::memcpy(out.data.data()+dst+to,&t,4);}
      if(aref){float source_intensity=0; if (!ai) std::memcpy(&source_intensity,in.data.data()+src+intensity_input_offset,4);
        uint16_t reflectivity=static_cast<uint16_t>(std::clamp(source_intensity,0.0f,65535.0f));
        std::memcpy(out.data.data()+dst+reflectivity_offset,&reflectivity,2);}
      if(aa){uint16_t ambient=0;std::memcpy(out.data.data()+dst+ambient_offset,&ambient,2);}
      if(arange){float x,y,z;std::memcpy(&x,in.data.data()+src+xoff,4);std::memcpy(&y,in.data.data()+src+yoff,4);std::memcpy(&z,in.data.data()+src+zoff,4);
        float meters=std::sqrt(x*x+y*y+z*z);uint32_t range=std::isfinite(meters)?static_cast<uint32_t>(meters*1000.0f):0;
        std::memcpy(out.data.data()+dst+range_offset,&range,4);}
    }
    out.is_dense=false; pub_->publish(std::move(out));
  }
  std::string input_,output_,frame_; double scan_period_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};
int main(int argc,char **argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<SimCloudFields>());rclcpp::shutdown();return 0;}
