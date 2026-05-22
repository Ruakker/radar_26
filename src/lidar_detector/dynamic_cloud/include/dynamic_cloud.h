#include <pcl/filters/passthrough.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <chrono>
#include <vector>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/impl/point_types.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include "pcl/io/pcd_io.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "radar_interfaces/msg/enemy_aerial_dart_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace tdt_radar {
class DynamicCloud : public rclcpp::Node {
public:
    DynamicCloud(const rclcpp::NodeOptions& node_options);
    ~DynamicCloud() {}

private:
    int                                              accumulate_time = 3;
    int                                              accumulate_count = 0;
    double                                           aerial_cluster_tolerance_ = 0.35;
    int                                              aerial_min_cluster_size_ = 5;
    int                                              aerial_max_cluster_size_ = 1000;
    int                                              dart_gate_min_cloud_size_ = 5;
    pcl::PointCloud<pcl::PointXYZ>::Ptr              map_cloud;
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> accumulated_clouds_;
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>
        other_accumulated_clouds_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr    pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr other_pub_;
    rclcpp::Publisher<radar_interfaces::msg::EnemyAerialDartStatus>::SharedPtr
        enemy_aerial_dart_pub_;
    void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void GetDynamicCloud(pcl::PointCloud<pcl::PointXYZ>& input_cloud,
                         pcl::PointCloud<pcl::PointXYZ>& output_cloud,
                         float threshold, int thread_num);
    pcl::KdTreeFLANN<pcl::PointXYZ> kd_Tree;
    tf2_ros::Buffer                 tf_buffer_;
    tf2_ros::TransformListener      tf_listener_;
};
}  // namespace tdt_radar