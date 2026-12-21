#include "pcd2pgm/pcd2pgm.hpp"

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/filters/approximate_voxel_grid.h>
#include <pcl/segmentation/progressive_morphological_filter.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/search/kdtree.h>

#include <cmath>
#include <filesystem>
#include <cctype>
#include <sstream>
#include <fstream>
#include <limits>

namespace pcd2pgm
{

Pcd2Pgm::Pcd2Pgm(const rclcpp::NodeOptions & options) : Node("pcd2pgm", options)
{
    // Common Parameters
    declare_parameter<std::string>("pcd_path", "");
    declare_parameter<std::string>("output_dir", "");
    declare_parameter<std::string>("save_map_name", "map");
    declare_parameter<double>("resolution", 0.05);
    declare_parameter<int>("min_points_per_cell", 1);
    declare_parameter<double>("h_min", 0.10);
    declare_parameter<double>("h_max", 2.00);
    declare_parameter<float>("downsample_leaf_size", 0.05);

    get_parameter("pcd_path", pcd_path_);
    get_parameter("output_dir", output_dir_);
    get_parameter("save_map_name", save_map_name_);
    get_parameter("resolution", resolution_);
    get_parameter("min_points_per_cell",min_points_per_cell_);
    get_parameter("h_min", h_min_);
    get_parameter("h_max", h_max_);
    get_parameter("downsample_leaf_size", downsample_leaf_size_);

    // ROI crop（可选，默认 ±1e9 不裁剪）：剔除点云中的离群点
    declare_parameter<double>("crop_x_min", -1e9);
    declare_parameter<double>("crop_x_max", 1e9);
    declare_parameter<double>("crop_y_min", -1e9);
    declare_parameter<double>("crop_y_max", 1e9);
    declare_parameter<double>("crop_z_min", -1e9);
    declare_parameter<double>("crop_z_max", 1e9);
    get_parameter("crop_x_min", crop_x_min_);
    get_parameter("crop_x_max", crop_x_max_);
    get_parameter("crop_y_min", crop_y_min_);
    get_parameter("crop_y_max", crop_y_max_);
    get_parameter("crop_z_min", crop_z_min_);
    get_parameter("crop_z_max", crop_z_max_);

    use_floor_plane_ = declare_parameter<bool>("use_floor_plane", false);
    floor_x_ = declare_parameter<double>("floor_x", 0.0);
    floor_y_ = declare_parameter<double>("floor_y", 0.0);
    floor_z_ = declare_parameter<double>("floor_z", 0.0);
    floor_tolerance_ = declare_parameter<double>("floor_tolerance", 0.10);
    unknown_without_floor_ = declare_parameter<bool>("unknown_without_floor", false);

    // PMF parameters
    declare_parameter<int>("max_window_size", 20);
    declare_parameter<double>("slope", 1.00);
    declare_parameter<double>("initial_distance", 0.50);
    declare_parameter<double>("max_distance", 3.00);
    get_parameter("max_window_size", max_window_size_);
    get_parameter("slope", slope_);
    get_parameter("initial_distance", initial_distance_);
    get_parameter("max_distance", max_distance_);

    // SOR parameters
    declare_parameter<int>("mean_k", 20);
    declare_parameter<double>("stddev_mul", 1.00);
    get_parameter("mean_k", mean_k_);
    get_parameter("stddev_mul", stddev_mul_);

    // Debug
    declare_parameter<bool>("save_all_cloud", false);
    get_parameter("save_all_cloud", save_all_cloud_);


    // 规范化输入/输出路径：
    //  - save_map_name 可写 "map"、"map.pgm"/"map.yaml"（自动去后缀），或直接给绝对路径 "/dir/name"
    //  - output_dir 为空时默认当前目录
    namespace fs = std::filesystem;
    if (save_map_name_.empty()) save_map_name_ = "map";
    {
        std::string lower = save_map_name_;
        for (auto &c : lower) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        auto ends_with = [&](const std::string &suffix) {
            return lower.size() > suffix.size() &&
                   lower.compare(lower.size() - suffix.size(), suffix.size(), suffix) == 0;
        };
        if (ends_with(".pgm")) {
            save_map_name_.erase(save_map_name_.size() - 4);
        } else if (ends_with(".yaml")) {
            save_map_name_.erase(save_map_name_.size() - 5);
        }
        fs::path name_path(save_map_name_);
        if (name_path.is_absolute()) {
            fs::path parent = name_path.parent_path();
            if (!parent.empty()) output_dir_ = parent.string();
            save_map_name_ = name_path.filename().string();
        }
    }
    if (output_dir_.empty()) output_dir_ = ".";
    {
        std::error_code ec;
        fs::path od(output_dir_);
        if (od.is_relative()) od = fs::absolute(od);
        output_dir_ = od.lexically_normal().string();
        if (!pcd_path_.empty()) {
            fs::path pp(pcd_path_);
            if (pp.is_relative()) pp = fs::absolute(pp);
            pcd_path_ = pp.lexically_normal().string();
        }
        fs::create_directories(output_dir_, ec);
        if (ec) {
            RCLCPP_ERROR(get_logger(), "Failed to create output_dir '%s': %s",
                         output_dir_.c_str(), ec.message().c_str());
            rclcpp::shutdown();
            return;
        }
    }

    if (pcd_path_.empty()) {
        RCLCPP_ERROR(get_logger(), "Parameter 'pcd_path' is empty.");
        rclcpp::shutdown();
        return;
    }
    RCLCPP_INFO(get_logger(), "Input PCD: %s -> output: %s/%s.pgm|.yaml",
                pcd_path_.c_str(), output_dir_.c_str(), save_map_name_.c_str());

    process();
    rclcpp::shutdown();
}

void Pcd2Pgm::process()
{
    // Load PCD file
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_path_, *cloud) != 0 || cloud->empty()) {
        RCLCPP_ERROR(get_logger(), "Failed to read PCD: %s", pcd_path_.c_str());
        return;
    }
    RCLCPP_INFO(get_logger(), "Loaded PCD: %zu points", cloud->size());

    // Crop ROI：去掉非有限值与 [min,max] 之外的离群点。
    // 若保留极少数远端离群点，包围盒会变成数百米，PCL VoxelGrid 会报
    // "Leaf size is too small ... Integer indices would overflow" 并跳过降采样。
    {
        const size_t before_crop = cloud->size();
        size_t w = 0;
        for (size_t i = 0; i < cloud->size(); ++i) {
            const auto & p = cloud->points[i];
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            if (p.x < crop_x_min_ || p.x > crop_x_max_ ||
                p.y < crop_y_min_ || p.y > crop_y_max_ ||
                p.z < crop_z_min_ || p.z > crop_z_max_) continue;
            cloud->points[w++] = p;
        }
        cloud->points.resize(w);
        cloud->width = static_cast<uint32_t>(w);
        cloud->height = 1;
        cloud->is_dense = true;
        RCLCPP_INFO(get_logger(), "Crop ROI: %zu -> %zu points (x[%.2f, %.2f] y[%.2f, %.2f] z[%.2f, %.2f])",
                    before_crop, w, crop_x_min_, crop_x_max_, crop_y_min_, crop_y_max_,
                    crop_z_min_, crop_z_max_);
        if (cloud->empty()) {
            RCLCPP_ERROR(get_logger(), "No points left after ROI crop.");
            return;
        }
    }

    // Downsample
    pcl::ApproximateVoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(cloud);
    vg.setLeafSize(downsample_leaf_size_, downsample_leaf_size_, downsample_leaf_size_);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_downsample(new pcl::PointCloud<pcl::PointXYZ>());
    vg.filter(*cloud_downsample);
    RCLCPP_INFO(get_logger(), "Downsample Point Cloud: %zu points", cloud_downsample->size());
    

    auto cloud_ground = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    auto cloud_nonground = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    const auto floor_height = [this](double x, double y) {
        return floor_x_ * x + floor_y_ * y + floor_z_;
    };
    if (use_floor_plane_) {
        for (const auto &point : cloud_downsample->points) {
            const double relative_z = point.z - floor_height(point.x, point.y);
            if (std::abs(relative_z) <= floor_tolerance_) {
                cloud_ground->push_back(point);
            } else if (relative_z >= h_min_ && relative_z <= h_max_) {
                cloud_nonground->push_back(point);
            }
        }
    } else {
        pcl::PointIndicesPtr ground_idx(new pcl::PointIndices);
        pcl::ProgressiveMorphologicalFilter<pcl::PointXYZ> pmf;
        pmf.setInputCloud(cloud_downsample);
        pmf.setMaxWindowSize(max_window_size_);
        pmf.setSlope(slope_);
        pmf.setInitialDistance(initial_distance_);
        pmf.setMaxDistance(max_distance_);
        pmf.extract(ground_idx->indices);

        pcl::ExtractIndices<pcl::PointXYZ> ex;
        ex.setInputCloud(cloud_downsample);
        ex.setIndices(ground_idx);
        ex.setNegative(false);
        ex.filter(*cloud_ground);
        ex.setNegative(true);
        ex.filter(*cloud_nonground);
    }

    // SOR
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_nonground_sor(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud_nonground);
    sor.setMeanK(mean_k_);
    sor.setStddevMulThresh(stddev_mul_);
    sor.setNegative(false);
    if (cloud_nonground->size() > static_cast<size_t>(mean_k_)) {
        sor.filter(*cloud_nonground_sor);
    } else {
        cloud_nonground_sor = cloud_nonground;
    }
    RCLCPP_INFO(get_logger(), "Ground: %zu, Non ground: %zu", cloud_ground->size(), cloud_nonground_sor->size());
    if (cloud_ground->empty()) {
        RCLCPP_ERROR(get_logger(), "No ground points detected. Check ground segmentation parameters.");
        return;
    }


    // Obstacle Cloud Extraction
    auto cloud_obstacles = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    if (use_floor_plane_) {
        cloud_obstacles = cloud_nonground_sor;
    } else {
        pcl::search::KdTree<pcl::PointXYZ>::Ptr kdtree(new pcl::search::KdTree<pcl::PointXYZ>());
        kdtree->setInputCloud(cloud_ground);

        cloud_obstacles->reserve(cloud_nonground_sor->size());

        std::vector<int> nn_idx; std::vector<float> nn_dist;
        const int K = 12;

        for (const auto &p : cloud_nonground_sor->points) {
            if (kdtree->nearestKSearch(p, K, nn_idx, nn_dist) <= 0) continue;
            double gz = 0.0; int cnt = 0;
          for (int idx : nn_idx) {
            if (idx < 0 || static_cast<size_t>(idx) >= cloud_ground->size()) continue;
            gz += cloud_ground->points[idx].z; cnt++;
          }
          if (cnt == 0) continue;
          gz /= static_cast<double>(cnt);

          double dz = static_cast<double>(p.z) - gz;
          if (dz >= h_min_ && dz <= h_max_) cloud_obstacles->push_back(p);
        }
    }
    RCLCPP_INFO(get_logger(), "Obstacle: %zu", cloud_obstacles->size());


    // Convert Obstacle Cloud to PGM and create yaml
    savePgmYaml(cloud_obstacles, cloud_ground, cloud);
    

    // Debug
    if (save_all_cloud_) {
        std::ostringstream oss_ds;    
        oss_ds << output_dir_ << "/cloud_downsample.pcd";
        pcl::io::savePCDFileBinary(oss_ds.str(), *cloud_downsample);
        RCLCPP_DEBUG(get_logger(), "Saved %zu points to %s", cloud_downsample->size(), oss_ds.str().c_str());

        std::ostringstream oss_g;
        oss_g << output_dir_ << "/cloud_ground.pcd";
        pcl::io::savePCDFileBinary(oss_g.str(), *cloud_ground);
        RCLCPP_DEBUG(get_logger(), "Saved %zu points to %s", cloud_ground->size(), oss_g.str().c_str());

        std::ostringstream oss_ng;
        oss_ng << output_dir_ << "/cloud_nonground.pcd";
        pcl::io::savePCDFileBinary(oss_ng.str(), *cloud_nonground_sor);
        RCLCPP_DEBUG(get_logger(), "Saved %zu points to %s", cloud_nonground_sor->size(), oss_ng.str().c_str());

        std::ostringstream oss_o;    
        oss_o << output_dir_ << "/cloud_obstacles.pcd";
        pcl::io::savePCDFileBinary(oss_o.str(), *cloud_obstacles);
        RCLCPP_DEBUG(get_logger(), "Saved %zu points to %s", cloud_obstacles->size(), oss_o.str().c_str());
    }

    return;
}

void Pcd2Pgm::savePgmYaml(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud_obstacles,
    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud_ground,
    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& cloud_input)
{
    namespace fs = std::filesystem;
    if (!cloud_obstacles || cloud_obstacles->empty()) {
        RCLCPP_WARN(get_logger(), "No obstacle points to save.");
        return;
    }

    std::error_code ec;
    fs::create_directories(output_dir_, ec);
    if (ec) {
        RCLCPP_ERROR(get_logger(), "Failed to create output_dir '%s': %s", output_dir_.c_str(), ec.message().c_str());
        return;
    }

    double min_x =  std::numeric_limits<double>::infinity();
    double min_y =  std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();

    const auto extend_bounds = [&](const auto &cloud) {
        for (const auto &p : cloud->points) {
            min_x = std::min(min_x, static_cast<double>(p.x));
            min_y = std::min(min_y, static_cast<double>(p.y));
            max_x = std::max(max_x, static_cast<double>(p.x));
            max_y = std::max(max_y, static_cast<double>(p.y));
        }
    };
    // Use every finite input point for the image extent, including ground and
    // points outside the obstacle-height band. The user can crop the PGM later.
    extend_bounds(cloud_input);

    if (!std::isfinite(min_x) || !std::isfinite(min_y) ||
        !std::isfinite(max_x) || !std::isfinite(max_y)) {
        RCLCPP_ERROR(get_logger(), "Invalid bbox for obstacles.");
        return;
    }

    min_x = std::floor(min_x / resolution_) * resolution_;
    min_y = std::floor(min_y / resolution_) * resolution_;
    // Include the cell containing the maximum coordinate.
    const int width  = std::max(1, (int)std::floor((max_x - min_x) / resolution_) + 1);
    const int height = std::max(1, (int)std::floor((max_y - min_y) / resolution_) + 1);

    std::vector<uint16_t> counters(width * height, 0);

    auto xy_to_index = [&](double x, double y)->int {
        int ix = (int)std::floor((x - min_x) / resolution_);
        int iy = (int)std::floor((y - min_y) / resolution_);
        if (ix < 0 || ix >= width || iy < 0 || iy >= height) return -1;
        return iy * width + ix;
    };

    for (const auto& p : cloud_obstacles->points) {
        int i = xy_to_index(p.x, p.y);
        if (i >= 0) counters[i] += 1;
    }

    std::vector<bool> observed_floor(width * height, false);
    if (unknown_without_floor_) {
        for (const auto &p : cloud_ground->points) {
            const int index = xy_to_index(p.x, p.y);
            if (index >= 0) observed_floor[index] = true;
        }
    }

    const std::string pgm = (fs::path(output_dir_) / (save_map_name_ + ".pgm")).string();
    std::ofstream ofs(pgm, std::ios::binary);
    if (!ofs) {
        RCLCPP_ERROR(get_logger(), "Failed to open PGM: %s", pgm.c_str());
        return;
    }

    ofs << "P5\n" << width << " " << height << "\n255\n";
    for (int y = height - 1; y >= 0; --y) {
        for (int x = 0; x < width; ++x) {
        int i = y * width + x;
        uint8_t pix = (!unknown_without_floor_ || observed_floor[i]) ? 254 : 205;
        if (counters[i] >= (uint16_t)min_points_per_cell_) pix = 0;
        ofs.write(reinterpret_cast<char*>(&pix), 1);
        }
    }
    ofs.close();

    const std::string yaml = (fs::path(output_dir_) / (save_map_name_ + ".yaml")).string();
    std::ofstream yfs(yaml);
    if (!yfs) {
        RCLCPP_ERROR(get_logger(), "Failed to open YAML: %s", yaml.c_str());
        return;
    }
    yfs << "image: " << (save_map_name_ + ".pgm") << "\n";
    yfs << "mode: trinary\n";
    yfs << "resolution: " << resolution_ << "\n";
    yfs << "origin: [" << min_x << ", " << min_y << ", 0.0]\n";
    yfs << "negate: 0\n";
    yfs << "occupied_thresh: 0.65\n";
    yfs << "free_thresh: 0.196\n";
    yfs.close();

    RCLCPP_INFO(get_logger(), "Saved map: %s, %s (w=%d, h=%d, res=%.3f)",
                pgm.c_str(), yaml.c_str(), width, height, resolution_);
}

}   // namespace pcd2pgm

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(pcd2pgm::Pcd2Pgm);