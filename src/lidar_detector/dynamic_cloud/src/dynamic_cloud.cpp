#include "dynamic_cloud.h"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pcl/common/centroid.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/time.hpp>

namespace tdt_radar {
DynamicCloud::DynamicCloud(const rclcpp::NodeOptions& node_options)
    : rclcpp::Node("dynamic_cloud", node_options),
      tf_buffer_(this->get_clock()),
      tf_listener_(tf_buffer_)
{
    RCLCPP_INFO(this->get_logger(), "Dynamic_cloud Node start");
    aerial_cluster_tolerance_ =
        this->declare_parameter<double>("aerial_cluster_tolerance", 0.35);
    aerial_min_cluster_size_ =
        this->declare_parameter<int>("aerial_min_cluster_size", 5);
    aerial_max_cluster_size_ =
        this->declare_parameter<int>("aerial_max_cluster_size", 1000);
    dart_gate_min_cloud_size_ =
        this->declare_parameter<int>("dart_gate_min_cloud_size", 5);

    auto temp_cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(
        new pcl::PointCloud<pcl::PointXYZ>);
    std::string map_pcd_path;
    try {
        map_pcd_path =
            ament_index_cpp::get_package_share_directory("localization") +
            "/config/RM2026.pcd";
    }
    catch (const std::exception& ex) {
        RCLCPP_ERROR(this->get_logger(),
                     "Failed to resolve localization share directory: %s",
                     ex.what());
        return;
    }

    if (pcl::io::loadPCDFile<pcl::PointXYZ>(map_pcd_path, *temp_cloud) ==
        -1) {
        RCLCPP_ERROR(this->get_logger(), "Couldn't read map file: %s",
                     map_pcd_path.c_str());
    }
    pcl::VoxelGrid<pcl::PointXYZ> sor;
    sor.setInputCloud(temp_cloud);
    sor.setLeafSize(0.1f, 0.1f, 0.1f);
    auto result = pcl::PointCloud<pcl::PointXYZ>::Ptr(
        new pcl::PointCloud<pcl::PointXYZ>);
    sor.filter(*result);
    map_cloud = result;
    kd_Tree.setInputCloud(map_cloud);

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/livox/lidar", 10,
        std::bind(&DynamicCloud::callback, this, std::placeholders::_1));
    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/livox/lidar_dynamic", 10);
    other_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/livox/lidar_other", 10);
    enemy_aerial_dart_pub_ =
        this->create_publisher<radar_interfaces::msg::EnemyAerialDartStatus>(
            "/perception/enemy_aerial_dart_status", 10);
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Dynamic Cloud Launch!");
}

void DynamicCloud::GetDynamicCloud(
    pcl::PointCloud<pcl::PointXYZ>& input_cloud,
    pcl::PointCloud<pcl::PointXYZ>& output_cloud, float threshold,
    int thread_num)
{
    int                                         K = 1;
    std::vector<std::thread>                    threads;
    std::vector<pcl::PointCloud<pcl::PointXYZ>> clouds(thread_num);
    auto start = std::chrono::system_clock::now();
    int  cloud_size = input_cloud.points.size();
    int  step = cloud_size / thread_num;
    for (int i = 0; i < thread_num; i++) {
        threads.push_back(std::thread([i, step, cloud_size, &clouds,
                                       &input_cloud, this, threshold, K]() {
            for (int j = i * step; j < (i + 1) * step; j++) {
                std::vector<int>   pointIdxNKNSearch(K);
                std::vector<float> pointNKNSquaredDistance(K);
                if (kd_Tree.nearestKSearch(input_cloud.points[j], K,
                                           pointIdxNKNSearch,
                                           pointNKNSquaredDistance) > 0) {
                    if (pointNKNSquaredDistance[0] > threshold) {
                        clouds[i].points.push_back(input_cloud.points[j]);
                    }
                }
            }
        }));
    }
    for (auto& t : threads) {
        t.join();
    }
    for (auto& cloud : clouds) {
        output_cloud += cloud;
    }
    auto end = std::chrono::system_clock::now();
}

void TransformCloud(pcl::PointCloud<pcl::PointXYZ>&      input_cloud,
                    pcl::PointCloud<pcl::PointXYZ>&      output_cloud,
                    geometry_msgs::msg::TransformStamped transform_stamped,
                    int                                  thread_num)
{
    std::vector<std::thread>                    threads;
    std::vector<pcl::PointCloud<pcl::PointXYZ>> clouds(thread_num);
    auto start = std::chrono::system_clock::now();
    int  cloud_size = input_cloud.points.size();
    int  step = cloud_size / thread_num;

    Eigen::Affine3f transform = Eigen::Affine3f::Identity();
    transform.translation() << transform_stamped.transform.translation.x,
        transform_stamped.transform.translation.y,
        transform_stamped.transform.translation.z;
    Eigen::Quaternionf rotation(transform_stamped.transform.rotation.w,
                                transform_stamped.transform.rotation.x,
                                transform_stamped.transform.rotation.y,
                                transform_stamped.transform.rotation.z);
    transform.rotate(rotation);

    for (int i = 0; i < thread_num; i++) {
        threads.push_back(std::thread(
            [i, step, cloud_size, &clouds, &input_cloud, transform]() {
                for (int j = i * step; j < (i + 1) * step && j < cloud_size;
                     j++) {
                    pcl::PointXYZ   point = input_cloud.points[j];
                    Eigen::Vector3f point_vec(point.x, point.y, point.z);
                    Eigen::Vector3f point_out = transform * point_vec;

                    pcl::PointXYZ transformed_point;
                    transformed_point.x = point_out.x();
                    transformed_point.y = point_out.y();
                    transformed_point.z = point_out.z();

                    clouds[i].points.push_back(transformed_point);
                }
            }));
    }

    for (auto& t : threads) {
        t.join();
    }
    for (auto& cloud : clouds) {
        output_cloud += cloud;
    }
    auto end = std::chrono::system_clock::now();
    RCLCPP_INFO(
        rclcpp::get_logger("rclcpp"), "transform time: %f",
        std::chrono::duration_cast<std::chrono::microseconds>(end - start)
                .count() /
            1000.0);
}

void DynamicCloud::callback(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    // vision_interface::msg::RadarWarn lidar_detect;
    auto dart_cloud_filter = [](pcl::PointXYZ& point) {
        // return (point.x > 28 - 0.5889 - 0.1885 && point.x < 28 - 0.5889) &&
        return (point.x > 27 && point.x < 28) &&
               (point.y > 3.725 && point.y < 4.725) &&
            //    (point.z > 2.4722 - 0.859 + 0.1 && point.z < 2.4722);
               (point.z > 2.0 && point.z < 3.0);
    };  // 飞镖检测

    // auto aerial_cloud_filter = [](pcl::PointXYZ& point) {
    //     return (point.x > 13 && point.x < 28 - 1.0) &&
    //            (point.y > 0.2 && point.y < 1.356 + 2.4 + 0.8) &&
    //            (point.z > 1.7 && point.z < 3);
    // };  // 飞机点云

    auto aerial_cloud_filter = [](pcl::PointXYZ& point) {
        return (point.x > 12 && point.x < 27) &&
               (point.y > 1 && point.y < 3.5) &&
               (point.z > 1.7 && point.z < 3);
    };  // 飞机点云

    auto receive_cloud = pcl::PointCloud<pcl::PointXYZ>();
    pcl::fromROSMsg(*msg, receive_cloud);

    std::chrono::steady_clock::time_point t1 =
        std::chrono::steady_clock::now();
    geometry_msgs::msg::TransformStamped transform_stamped;
    auto ta = std::chrono::steady_clock::now();
    try {
        transform_stamped = tf_buffer_.lookupTransform(
            "rm_frame", msg->header.frame_id, tf2::TimePointZero);
    }
    catch (tf2::TransformException& ex) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Transform error: %s",
                     ex.what());
        return;
    }
    pcl::PointCloud<pcl::PointXYZ> transformed_cloud;
    auto                           transform = Eigen::Affine3f::Identity();
    transform.translation() << transform_stamped.transform.translation.x,
        transform_stamped.transform.translation.y,
        transform_stamped.transform.translation.z;
    Eigen::Quaternionf rotation(transform_stamped.transform.rotation.w,
                                transform_stamped.transform.rotation.x,
                                transform_stamped.transform.rotation.y,
                                transform_stamped.transform.rotation.z);
    transform.rotate(rotation);
    pcl::transformPointCloud(receive_cloud, transformed_cloud, transform);
    pcl::PointCloud<pcl::PointXYZ> filtered_cloud;
    pcl::PointCloud<pcl::PointXYZ> other_filtered_cloud;
    for (size_t i = 0; i < transformed_cloud.size(); i++) {
        auto& point = transformed_cloud.points[i];
        if (point.x < 3 || point.x > 28 || point.y < 0 || point.y > 15 ||
            point.z < 0 || point.z > 1.4 ||
            (point.y > 0 && point.y < 5 && point.x > 25) ||
            ((21.5 - 2.9 / sqrt(2)) < (point.x + point.y) &&
             (point.x + point.y) < (21.5 + 2.9 / sqrt(2)) &&
             (-6.5 - 0.9 / sqrt(2)) < (point.y - point.x) &&
             (point.y - point.x) < (-6.5 + 0.9 / sqrt(2)))) {
            if ((point.x > 28 - 0.5889 - 0.1885 && point.x < 28 - 0.5889) &&
                    (point.y > 3.925 && point.y < 4.525) &&
                    (point.z > 2.4722 - 0.859 + 0.1 && point.z < 2.4722) ||
                (point.x > 13 && point.x < 27.5) &&
                    (point.y > 0.2 && point.y < 1.356 + 2.4 + 0.8) &&
                    (point.z > 1.7 && point.z < 3)) {
                other_filtered_cloud.push_back(point);
            }
            continue;
        }
        filtered_cloud.push_back(point);
    }
    pcl::PointCloud<pcl::PointXYZ> dynamic_pointcloud;
    GetDynamicCloud(filtered_cloud, dynamic_pointcloud, 0.1, 12);

    if (accumulate_count < accumulate_time) {
        accumulated_clouds_.push_back(dynamic_pointcloud.makeShared());
        other_accumulated_clouds_.push_back(
            other_filtered_cloud.makeShared());
        accumulate_count++;
    } else {
        accumulated_clouds_.erase(accumulated_clouds_.begin());
        accumulated_clouds_.push_back(dynamic_pointcloud.makeShared());
        other_accumulated_clouds_.erase(other_accumulated_clouds_.begin());
        other_accumulated_clouds_.push_back(
            other_filtered_cloud.makeShared());
    }
    pcl::PointCloud<pcl::PointXYZ> accumulated_cloud;
    for (auto it = accumulated_clouds_.begin();
         it != accumulated_clouds_.end(); ++it) {
        accumulated_cloud += **it;
    }
    pcl::PointCloud<pcl::PointXYZ> other_accumulated_cloud;
    for (auto it = other_accumulated_clouds_.begin();
         it != other_accumulated_clouds_.end(); ++it) {
        other_accumulated_cloud += **it;
    }
    ta = std::chrono::steady_clock::now();
    sensor_msgs::msg::PointCloud2 output;
    accumulated_cloud.header.frame_id = "rm_frame";
    other_accumulated_cloud.header.frame_id = "rm_frame";
    pcl::toROSMsg(accumulated_cloud, output);
    output.header.frame_id = "rm_frame";
    output.header.stamp = msg->header.stamp;
    pub_->publish(output);

    pcl::toROSMsg(other_accumulated_cloud, output);
    other_pub_->publish(output);
    pcl::PointCloud<pcl::PointXYZ> dart_cloud;
    for (size_t i = 0; i < other_accumulated_cloud.size(); i++) {
        auto& point = other_accumulated_cloud.points[i];
        if (dart_cloud_filter(point)) {
            dart_cloud.push_back(point);
        }
    }

    const bool enemy_dart_gate_active =
        dart_cloud.size() > static_cast<size_t>(dart_gate_min_cloud_size_);
    if (enemy_dart_gate_active) {
        RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "Find dart cloud!");
        RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "Dart cloud size: %zu",
                    dart_cloud.size());
        // lidar_detect.dart_state = 1;
    }

    pcl::PointCloud<pcl::PointXYZ> aerial_cloud;

    for (size_t i = 0; i < other_accumulated_cloud.size(); i++) {
        auto& point = other_accumulated_cloud.points[i];
        if (aerial_cloud_filter(point)) {
            aerial_cloud.push_back(point);
        }
    }

    radar_interfaces::msg::EnemyAerialDartStatus enemy_state_msg;
    enemy_state_msg.header = msg->header;
    enemy_state_msg.header.frame_id = "rm_frame";
    enemy_state_msg.enemy_aerial_valid = false;
    enemy_state_msg.enemy_aerial_x = 0.0f;
    enemy_state_msg.enemy_aerial_y = 0.0f;
    enemy_state_msg.enemy_aerial_z = 0.0f;
    enemy_state_msg.aerial_largest_cluster_size = 0;
    enemy_state_msg.aerial_total_clusters = 0;
    enemy_state_msg.enemy_dart_gate_active = enemy_dart_gate_active;
    enemy_state_msg.dart_gate_cloud_size = static_cast<uint32_t>(dart_cloud.size());

    if (aerial_cloud.empty()) {
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"),
                    "Aerial cluster not found: aerial_cloud is empty.");
    } else {
        auto aerial_cloud_ptr = aerial_cloud.makeShared();
        auto cluster_tree =
            pcl::search::KdTree<pcl::PointXYZ>::Ptr(
                new pcl::search::KdTree<pcl::PointXYZ>);
        cluster_tree->setInputCloud(aerial_cloud_ptr);

        std::vector<pcl::PointIndices> cluster_indices;
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        ec.setClusterTolerance(aerial_cluster_tolerance_);
        ec.setMinClusterSize(aerial_min_cluster_size_);
        ec.setMaxClusterSize(aerial_max_cluster_size_);
        ec.setSearchMethod(cluster_tree);
        ec.setInputCloud(aerial_cloud_ptr);
        ec.extract(cluster_indices);

        if (cluster_indices.empty()) {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"),
                        "Aerial cluster not found: cluster_indices is empty.");
        } else {
            const pcl::PointIndices* largest_cluster = &cluster_indices.front();
            for (const auto& cluster : cluster_indices) {
                if (cluster.indices.size() > largest_cluster->indices.size()) {
                    largest_cluster = &cluster;
                }
            }

            Eigen::Vector4f centroid;
            pcl::compute3DCentroid(
                *aerial_cloud_ptr, largest_cluster->indices, centroid);

            enemy_state_msg.enemy_aerial_valid = true;
            enemy_state_msg.enemy_aerial_x = centroid[0];
            enemy_state_msg.enemy_aerial_y = centroid[1];
            enemy_state_msg.enemy_aerial_z = centroid[2];
            enemy_state_msg.aerial_largest_cluster_size =
                static_cast<uint32_t>(largest_cluster->indices.size());
            enemy_state_msg.aerial_total_clusters =
                static_cast<uint32_t>(cluster_indices.size());

            RCLCPP_INFO(
                rclcpp::get_logger("rclcpp"),
                "Aerial centroid: x=%.3f, y=%.3f, z=%.3f, largest_cluster_size=%zu, total_clusters=%zu",
                centroid[0], centroid[1], centroid[2],
                largest_cluster->indices.size(), cluster_indices.size());
        }
    }

    enemy_aerial_dart_pub_->publish(enemy_state_msg);


    // detect_pub_->publish(lidar_detect);
    std::chrono::steady_clock::time_point t2 =
        std::chrono::steady_clock::now();
    RCLCPP_INFO(
        rclcpp::get_logger("rclcpp"), "Dynamic callback time: %f",
        std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1)
                .count() /
            1000.0);
}
}  // namespace tdt_radar

RCLCPP_COMPONENTS_REGISTER_NODE(tdt_radar::DynamicCloud)
