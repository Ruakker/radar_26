#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include <pcl/common/common.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace tdt_radar {

class MapBuilder : public rclcpp::Node {
public:
  explicit MapBuilder(const rclcpp::NodeOptions &options)
      : Node("map_builder", options), map_cloud_(new pcl::PointCloud<pcl::PointXYZ>) {
    input_topic_ = declare_parameter<std::string>("input_topic", "/livox/lidar");
    output_pcd_path_ = declare_parameter<std::string>("output_pcd_path", "/tmp/radar_map.pcd");
    save_every_n_frames_ = declare_parameter<int>("save_every_n_frames", 20);

    min_range_ = declare_parameter<double>("min_range", 1.0);
    max_range_ = declare_parameter<double>("max_range", 80.0);

    min_x_ = declare_parameter<double>("min_x", -80.0);
    max_x_ = declare_parameter<double>("max_x", 80.0);
    min_y_ = declare_parameter<double>("min_y", -80.0);
    max_y_ = declare_parameter<double>("max_y", 80.0);
    min_z_ = declare_parameter<double>("min_z", -5.0);
    max_z_ = declare_parameter<double>("max_z", 10.0);

    voxel_leaf_size_ = declare_parameter<double>("voxel_leaf_size", 0.10);
    pass_leaf_size_ = declare_parameter<double>("pass_leaf_size", 0.05);
    max_points_ = declare_parameter<int>("max_points", 1200000);

    publish_topic_ = declare_parameter<std::string>("publish_topic", "/livox/built_map");
    publish_period_ms_ = declare_parameter<int>("publish_period_ms", 1000);

    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, rclcpp::SensorDataQoS(),
        std::bind(&MapBuilder::onPointCloud, this, std::placeholders::_1));

    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(publish_topic_, 10);

    timer_ = create_wall_timer(std::chrono::milliseconds(publish_period_ms_),
                               std::bind(&MapBuilder::onTimer, this));

    RCLCPP_INFO(get_logger(),
                "MapBuilder started. input_topic=%s output_pcd_path=%s save_every_n_frames=%d",
                input_topic_.c_str(), output_pcd_path_.c_str(), save_every_n_frames_);
  }

  ~MapBuilder() override { saveMap("shutdown"); }

private:
  void onPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*msg, *cloud);
    if (cloud->empty()) {
      return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>());
    filtered->reserve(cloud->size());

    for (const auto &pt : cloud->points) {
      const bool finite = std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z);
      if (!finite) {
        continue;
      }

      const double range = std::sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);
      if (range < min_range_ || range > max_range_) {
        continue;
      }

      if (pt.x < min_x_ || pt.x > max_x_ || pt.y < min_y_ || pt.y > max_y_ || pt.z < min_z_ ||
          pt.z > max_z_) {
        continue;
      }

      filtered->push_back(pt);
    }

    if (filtered->empty()) {
      return;
    }

    if (pass_leaf_size_ > 0.0) {
      pcl::VoxelGrid<pcl::PointXYZ> frame_voxel;
      frame_voxel.setLeafSize(pass_leaf_size_, pass_leaf_size_, pass_leaf_size_);
      frame_voxel.setInputCloud(filtered);
      pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled(new pcl::PointCloud<pcl::PointXYZ>());
      frame_voxel.filter(*downsampled);
      filtered.swap(downsampled);
    }

    *map_cloud_ += *filtered;

    if (voxel_leaf_size_ > 0.0) {
      pcl::VoxelGrid<pcl::PointXYZ> map_voxel;
      map_voxel.setLeafSize(voxel_leaf_size_, voxel_leaf_size_, voxel_leaf_size_);
      map_voxel.setInputCloud(map_cloud_);
      pcl::PointCloud<pcl::PointXYZ>::Ptr compact(new pcl::PointCloud<pcl::PointXYZ>());
      map_voxel.filter(*compact);
      map_cloud_.swap(compact);
    }

    if (max_points_ > 0 && static_cast<int>(map_cloud_->size()) > max_points_) {
      const float box_scale = std::max(std::max(std::abs(min_x_), std::abs(max_x_)),
                                       std::max(std::abs(min_y_), std::abs(max_y_)));
      pcl::CropBox<pcl::PointXYZ> crop;
      crop.setInputCloud(map_cloud_);
      crop.setMin(Eigen::Vector4f(-box_scale, -box_scale, static_cast<float>(min_z_), 1.0f));
      crop.setMax(Eigen::Vector4f(box_scale, box_scale, static_cast<float>(max_z_), 1.0f));
      pcl::PointCloud<pcl::PointXYZ>::Ptr cropped(new pcl::PointCloud<pcl::PointXYZ>());
      crop.filter(*cropped);
      map_cloud_.swap(cropped);
    }

    last_stamp_ = msg->header.stamp;
    frame_count_++;

    if (save_every_n_frames_ > 0 && (frame_count_ % save_every_n_frames_ == 0)) {
      saveMap("periodic");
    }
  }

  void onTimer() {
    if (map_cloud_->empty()) {
      return;
    }

    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*map_cloud_, out);
    out.header.frame_id = "livox_frame";
    out.header.stamp = last_stamp_.nanoseconds() == 0 ? now() : last_stamp_;
    map_pub_->publish(out);
  }

  void saveMap(const std::string &reason) {
    if (map_cloud_->empty()) {
      return;
    }

    const int ret = pcl::io::savePCDFileBinary(output_pcd_path_, *map_cloud_);
    if (ret == 0) {
      RCLCPP_INFO(get_logger(), "Saved %zu points to %s (%s)", map_cloud_->size(),
                  output_pcd_path_.c_str(), reason.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "Failed to save PCD to %s, code=%d", output_pcd_path_.c_str(),
                   ret);
    }
  }

private:
  std::string input_topic_;
  std::string output_pcd_path_;
  std::string publish_topic_;

  int save_every_n_frames_{};
  int max_points_{};
  int publish_period_ms_{};
  std::size_t frame_count_ = 0;

  double min_range_{};
  double max_range_{};
  double min_x_{};
  double max_x_{};
  double min_y_{};
  double max_y_{};
  double min_z_{};
  double max_z_{};
  double voxel_leaf_size_{};
  double pass_leaf_size_{};

  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};

  pcl::PointCloud<pcl::PointXYZ>::Ptr map_cloud_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace tdt_radar

RCLCPP_COMPONENTS_REGISTER_NODE(tdt_radar::MapBuilder)
