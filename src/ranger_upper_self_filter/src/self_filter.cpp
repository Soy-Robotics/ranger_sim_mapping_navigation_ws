#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;
using Vec = std::array<double, 3>;
using Cell = std::array<int, 3>;

class SurfaceMask {
public:
  SurfaceMask(const std::filesystem::path & path, double tolerance)
  : step_(std::max(tolerance / 5.0, 0.003))
  {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
      throw std::runtime_error("Cannot open CAD mask: " + path.string());
    }
    std::array<float, 3> point;
    std::vector<Vec> samples;
    low_.fill(std::numeric_limits<double>::infinity());
    high_.fill(-std::numeric_limits<double>::infinity());
    while (file.read(reinterpret_cast<char *>(point.data()), sizeof(point))) {
      Vec sample{point[0], point[1], point[2]};
      if (!std::all_of(sample.begin(), sample.end(), [](double v) {return std::isfinite(v);})) {
        throw std::runtime_error("CAD mask contains a non-finite point");
      }
      for (size_t i = 0; i < 3; ++i) {
        low_[i] = std::min(low_[i], sample[i] - tolerance);
        high_[i] = std::max(high_[i], sample[i] + tolerance);
      }
      samples.push_back(sample);
    }
    if (samples.empty() || file.gcount() != 0) {
      throw std::runtime_error("CAD mask is empty or truncated");
    }
    for (size_t i = 0; i < 3; ++i) {
      origin_[i] = static_cast<int>(std::floor(low_[i] / step_));
      extent_[i] = static_cast<int>(std::floor(high_[i] / step_)) - origin_[i] + 1;
    }
    grid_.resize(static_cast<size_t>(extent_[0]) * extent_[1] * extent_[2]);

    // Mark a voxel only when its entire volume is within the requested tolerance.
    const double limit = tolerance - std::sqrt(3.0) * step_ / 2.0;
    const int n = static_cast<int>(std::ceil(tolerance / step_));
    for (const auto & s : samples) {
      const Cell origin = cell(s);
      for (int i = -n; i <= n; ++i) {
        for (int j = -n; j <= n; ++j) {
          for (int k = -n; k <= n; ++k) {
            const Cell bin{origin[0] + i, origin[1] + j, origin[2] + k};
            double squared = 0.0;
            for (size_t a = 0; a < 3; ++a) {
              const double diff = (bin[a] + origin_[a] + 0.5) * step_ - s[a];
              squared += diff * diff;
            }
            if (squared <= limit * limit && in_grid(bin)) {
              grid_[index(bin)] = 1;
            }
          }
        }
      }
    }
  }

  bool contains(const Vec & point) const
  {
    for (size_t i = 0; i < 3; ++i) {
      if (!(point[i] >= low_[i] && point[i] <= high_[i])) {
        return false;
      }
    }
    const Cell bin = cell(point);
    return in_grid(bin) && grid_[index(bin)];
  }

private:
  Cell cell(const Vec & p) const
  {
    return {
      static_cast<int>(std::floor(p[0] / step_)) - origin_[0],
      static_cast<int>(std::floor(p[1] / step_)) - origin_[1],
      static_cast<int>(std::floor(p[2] / step_)) - origin_[2]};
  }

  bool in_grid(const Cell & p) const
  {
    return p[0] >= 0 && p[0] < extent_[0] && p[1] >= 0 && p[1] < extent_[1] &&
           p[2] >= 0 && p[2] < extent_[2];
  }

  size_t index(const Cell & p) const
  {
    return (static_cast<size_t>(p[0]) * extent_[1] + p[1]) * extent_[2] + p[2];
  }

  double step_;
  Vec low_, high_;
  Cell origin_, extent_;
  std::vector<uint8_t> grid_;
};

struct Coordinate {
  size_t offset;
  size_t size;
};

Coordinate find_coordinate(const Cloud & cloud, const std::string & name)
{
  for (const auto & f : cloud.fields) {
    if (f.name != name) {
      continue;
    }
    const size_t size =
      f.datatype == Field::FLOAT32 ? 4 : (f.datatype == Field::FLOAT64 ? 8 : 0);
    if (!size || f.count != 1 || size + f.offset > cloud.point_step) {
      break;
    }
    return {f.offset, size};
  }
  throw std::runtime_error("Invalid PointCloud2 coordinate: " + name);
}

template<typename T>
T read_scalar(const uint8_t * source, bool swap)
{
  T value;
  auto * bytes = reinterpret_cast<uint8_t *>(&value);
  std::copy_n(source, sizeof(T), bytes);
  if (swap) {
    std::reverse(bytes, bytes + sizeof(T));
  }
  return value;
}

template<typename T>
void write_nan(uint8_t * destination, bool swap)
{
  const T value = std::numeric_limits<T>::quiet_NaN();
  const auto * bytes = reinterpret_cast<const uint8_t *>(&value);
  std::copy_n(bytes, sizeof(T), destination);
  if (swap) {
    std::reverse(destination, destination + sizeof(T));
  }
}

std::string strip_frame_slash(const std::string & value)
{
  return !value.empty() && value.front() == '/' ? value.substr(1) : value;
}

class SelfFilter : public rclcpp::Node {
public:
  SelfFilter()
  : Node("ranger_upper_self_filter")
  {
    const auto input = declare_parameter<std::string>("input_topic", "/ouster/points");
    const auto output = declare_parameter<std::string>("output_topic", "/ouster/points_filtered");
    frame_ = strip_frame_slash(declare_parameter<std::string>("frame_id", "os_lidar"));
    navigation_slice_ = declare_parameter("navigation_slice", false);
    slice_min_z_ = declare_parameter("slice_min_z", -0.15);
    slice_max_z_ = declare_parameter("slice_max_z", 0.15);
    if (navigation_slice_ && !(slice_min_z_ < slice_max_z_)) {
      throw std::runtime_error("slice_min_z must be less than slice_max_z");
    }
    const double tolerance = declare_parameter("tolerance_m", 0.02);
    if (!(tolerance >= 0.005 && tolerance <= 0.08)) {
      throw std::runtime_error("tolerance_m must be between 0.005 and 0.08");
    }
    const Vec angles = pose_parameter("model_from_input_rpy");
    translation_ = pose_parameter("model_from_input_xyz");
    transform_ = angles != Vec{} || translation_ != Vec{};
    const auto [roll, pitch, yaw] = angles;
    const double cr = std::cos(roll), cp = std::cos(pitch), cy = std::cos(yaw);
    const double sr = std::sin(roll), sp = std::sin(pitch), sy = std::sin(yaw);
    rotation_ = {{
      {cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr},
      {sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr},
      {-sp, cp*sr, cp*cr}}};
    if (get_node_topics_interface()->resolve_topic_name(input) ==
      get_node_topics_interface()->resolve_topic_name(output)) {
      throw std::runtime_error("Input and output topics must be different");
    }
    const auto share = ament_index_cpp::get_package_share_directory("ranger_upper_self_filter");
    const bool rev8 = declare_parameter("os1_rev8", false);
    mask_ = std::make_unique<SurfaceMask>(
      std::filesystem::path(share) / (rev8 ? "data/rev8_returns.xyz" : "data/body_returns.xyz"), tolerance);

    rclcpp::SensorDataQoS cloud_qos;
    if (rev8) cloud_qos.reliable().keep_last(8);
    publisher_ = create_publisher<Cloud>(output, cloud_qos);
    subscription_ = create_subscription<Cloud>(
      input, cloud_qos, [this](Cloud::UniquePtr cloud) {filter(std::move(cloud));});
  }

private:
  Vec pose_parameter(const std::string & name)
  {
    const auto values = declare_parameter<std::vector<double>>(name, {0., 0., 0.});
    if (values.size() != 3 ||
      !std::all_of(values.begin(), values.end(), [](double v) {return std::isfinite(v);})) {
      throw std::runtime_error(name + " must be a finite triple");
    }
    return {values[0], values[1], values[2]};
  }

  void filter(Cloud::UniquePtr cloud)
  {
    if (strip_frame_slash(cloud->header.frame_id) != frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Expected frame %s; got %s", frame_.c_str(), cloud->header.frame_id.c_str());
      return;
    }
    if (!cloud->width || !cloud->height) {
      publisher_->publish(std::move(cloud));
      return;
    }
    if (static_cast<size_t>(cloud->point_step) * cloud->width > cloud->row_step ||
      static_cast<size_t>(cloud->row_step) * cloud->height > cloud->data.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid PointCloud2 dimensions");
      return;
    }
    std::array<Coordinate, 3> fields;
    try {
      fields = {find_coordinate(*cloud, "x"), find_coordinate(*cloud, "y"), find_coordinate(*cloud, "z")};
    } catch (const std::runtime_error & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      return;
    }
    const uint16_t endian_word = 1;
    const bool host_big = *reinterpret_cast<const uint8_t *>(&endian_word) == 0;
    const bool swap = cloud->is_bigendian != host_big;
    for (size_t row = 0; row < cloud->height; ++row) {
      auto * cursor = cloud->data.data() + row * cloud->row_step;
      for (size_t col = 0; col < cloud->width; ++col, cursor += cloud->point_step) {
        if (navigation_slice_) {
          const auto & z_field = fields[2];
          const double z = z_field.size == 4 ? read_scalar<float>(cursor + z_field.offset, swap) :
            read_scalar<double>(cursor + z_field.offset, swap);
          if (!(z >= slice_min_z_ && z <= slice_max_z_)) {
            if (z_field.size == 4) {
              write_nan<float>(cursor + z_field.offset, swap);
            } else {
              write_nan<double>(cursor + z_field.offset, swap);
            }
            cloud->is_dense = false;
            continue;
          }
        }
        Vec point;
        for (size_t i = 0; i < 3; ++i) {
          auto & f = fields[i];
          point[i] = f.size == 4 ? read_scalar<float>(cursor + f.offset, swap) :
            read_scalar<double>(cursor + f.offset, swap);
        }
        Vec model = point;
        if (transform_) {
          for (size_t i = 0; i < 3; ++i) {
            model[i] = translation_[i] + rotation_[i][0]*point[0] +
              rotation_[i][1]*point[1] + rotation_[i][2]*point[2];
          }
        }
        if (!mask_->contains(model)) {
          continue;
        }
        for (const auto & f : fields) {
          if (f.size == 4) {
            write_nan<float>(cursor + f.offset, swap);
          } else {
            write_nan<double>(cursor + f.offset, swap);
          }
        }
        cloud->is_dense = false;
      }
    }
    publisher_->publish(std::move(cloud));
  }

  std::string frame_;
  bool navigation_slice_;
  double slice_min_z_, slice_max_z_;
  bool transform_;
  Vec translation_;
  std::array<Vec, 3> rotation_;
  std::unique_ptr<SurfaceMask> mask_;
  rclcpp::Publisher<Cloud>::SharedPtr publisher_;
  rclcpp::Subscription<Cloud>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SelfFilter>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("ranger_upper_self_filter"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

