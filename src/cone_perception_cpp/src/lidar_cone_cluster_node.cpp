#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/conversions.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/centroid.h>
#include <pcl/common/common.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>

#include <Eigen/Core>

#include <cmath>
#include <limits>

#include <mutex>
#include <vector>
#include <list>

namespace cone_perception_cpp
{

struct TrackedObject
{
  int id;
  geometry_msgs::msg::Pose pose;
  rclcpp::Time last_seen;
  int age {0};
  int hits {0};
  int misses {0};

  static int next_id;

  TrackedObject(const geometry_msgs::msg::Pose& p, const rclcpp::Time& t)
  : pose(p), last_seen(t), age(1), hits(1), misses(0)
  {
    id = next_id++;
  }
};
int TrackedObject::next_id = 0;


class LidarConeClusterNode : public rclcpp::Node
{
public:
  LidarConeClusterNode()
  : Node("lidar_cone_cluster_node_cpp")
  {
    pointcloud_topic_ = this->declare_parameter<std::string>("pointcloud_topic", "/lidar/points");
    output_topic_ = this->declare_parameter<std::string>("output_topic", "/cone_lidar_clusters");
    z_min_ = this->declare_parameter<double>("z_min", -1.2);
    z_max_ = this->declare_parameter<double>("z_max", 1.5);
    x_min_ = this->declare_parameter<double>("x_min", 0.0);
    x_max_ = this->declare_parameter<double>("x_max", 40.0);
    y_abs_max_ = this->declare_parameter<double>("y_abs_max", 8.0);
    min_cluster_size_ = this->declare_parameter<int>("min_cluster_points", 12);
    max_cluster_size_ = this->declare_parameter<int>("max_cluster_points", 4000);

    min_width_ = this->declare_parameter<double>("min_width", 0.1);
    max_width_ = this->declare_parameter<double>("max_width", 0.5);
    min_height_ = this->declare_parameter<double>("min_height", 0.2);
    max_height_ = this->declare_parameter<double>("max_height", 0.8);
    min_depth_ = this->declare_parameter<double>("min_depth", 0.1);
    max_depth_ = this->declare_parameter<double>("max_depth", 0.5);

    zone_distances_ = this->declare_parameter<std::vector<double>>("zone_distances", {5.0, 10.0, 20.0, 30.0, 40.0});
    zone_tolerances_ = this->declare_parameter<std::vector<double>>("zone_tolerances", {0.2, 0.3, 0.4, 0.5, 0.7});

    if (zone_distances_.size() != zone_tolerances_.size()) {
      RCLCPP_ERROR(this->get_logger(), "zone_distances and zone_tolerances must have the same size!");
      throw std::runtime_error("Invalid zone configuration");
    }

    sac_distance_threshold_ = this->declare_parameter<double>("sac_distance_threshold", 0.1);
    sac_max_iterations_ = this->declare_parameter<int>("sac_max_iterations", 100);

    tracking_association_threshold_ = this->declare_parameter<double>("tracking_association_threshold", 0.75);
    tracking_unseen_threshold_ = this->declare_parameter<int>("tracking_unseen_threshold", 3);
    tracking_confirmation_threshold_ = this->declare_parameter<int>("tracking_confirmation_threshold", 3);
    tracking_smoothing_factor_ = this->declare_parameter<double>("tracking_smoothing_factor", 0.3);

    rclcpp::QoS qos(rclcpp::KeepLast(10));
    qos.best_effort();

    pointcloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      pointcloud_topic_, qos,
      std::bind(&LidarConeClusterNode::pointcloudCallback, this, std::placeholders::_1));

    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(output_topic_, 10);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/cone_lidar_clusters_markers", 10);

    RCLCPP_INFO(this->get_logger(),
                "LiDAR cone cluster node (C++) ready. topic=%s, output=%s, min_pts=%d",
                pointcloud_topic_.c_str(), output_topic_.c_str(), min_cluster_size_);
  }

private:
  void pointcloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    filtered_cloud->header = cloud->header;
    filtered_cloud->reserve(cloud->size());
    for (const auto &pt : cloud->points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
        if (pt.z < z_min_ || pt.z > z_max_) continue;
        if (pt.x < x_min_ || pt.x > x_max_) continue;
        if (std::abs(pt.y) > y_abs_max_) continue;
        filtered_cloud->push_back(pt);
    }

    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointCloud<pcl::PointXYZ>::Ptr nonground_cloud(new pcl::PointCloud<pcl::PointXYZ>);

    if (!filtered_cloud->empty()) {
      pcl::SACSegmentation<pcl::PointXYZ> seg;
      seg.setOptimizeCoefficients(true);
      seg.setModelType(pcl::SACMODEL_PLANE);
      seg.setMethodType(pcl::SAC_RANSAC);
      seg.setMaxIterations(sac_max_iterations_);
      seg.setDistanceThreshold(sac_distance_threshold_);
      seg.setInputCloud(filtered_cloud);
      seg.segment(*inliers, *coefficients);
    }

    if (inliers->indices.empty()) {
        nonground_cloud = filtered_cloud;
    } else {
        pcl::ExtractIndices<pcl::PointXYZ> extract;
        extract.setInputCloud(filtered_cloud);
        extract.setIndices(inliers);
        extract.setNegative(true);
        extract.filter(*nonground_cloud);
    }

    std::vector<geometry_msgs::msg::Pose> current_detections;
    double last_dist = 0.0;

    for (size_t i = 0; i < zone_distances_.size(); ++i) {
        double max_dist = zone_distances_[i];
        double tolerance = zone_tolerances_[i];

        pcl::PointCloud<pcl::PointXYZ>::Ptr zone_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        zone_cloud->header = nonground_cloud->header;
        for (const auto &pt : nonground_cloud->points) {
            double distance = std::sqrt(pt.x * pt.x + pt.y * pt.y);
            if (distance >= last_dist && distance < max_dist) {
                zone_cloud->push_back(pt);
            }
        }
        last_dist = max_dist;

        if (zone_cloud->empty()) continue;

        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(zone_cloud);

        std::vector<pcl::PointIndices> cluster_indices;
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        ec.setClusterTolerance(tolerance);
        ec.setMinClusterSize(min_cluster_size_);
        ec.setMaxClusterSize(max_cluster_size_);
        ec.setSearchMethod(tree);
        ec.setInputCloud(zone_cloud);
        ec.extract(cluster_indices);

        for (const auto &indices : cluster_indices) {
            pcl::PointCloud<pcl::PointXYZ>::Ptr cluster_cloud(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::copyPointCloud(*zone_cloud, indices, *cluster_cloud);

            pcl::PointXYZ min_pt, max_pt;
            pcl::getMinMax3D(*cluster_cloud, min_pt, max_pt);

            double width = max_pt.y - min_pt.y;
            double depth = max_pt.x - min_pt.x;
            double height = max_pt.z - min_pt.z;

            if (width >= min_width_ && width <= max_width_ &&
                depth >= min_depth_ && depth <= max_depth_ &&
                height >= min_height_ && height <= max_height_)
            {
                Eigen::Vector4f centroid;
                pcl::compute3DCentroid(*cluster_cloud, centroid);
                geometry_msgs::msg::Pose pose;
                pose.position.x = centroid.x();
                pose.position.y = centroid.y();
                pose.position.z = centroid.z();
                pose.orientation.w = 1.0;
                current_detections.push_back(pose);
            }
        }
    }

    std::vector<bool> detection_matched(current_detections.size(), false);
    
    for (auto& track : tracks_) {
        track.age++;
        double min_dist = std::numeric_limits<double>::max();
        int best_match_idx = -1;

        for (size_t i = 0; i < current_detections.size(); ++i) {
            if (detection_matched[i]) continue;

            double dx = track.pose.position.x - current_detections[i].position.x;
            double dy = track.pose.position.y - current_detections[i].position.y;
            double dist = std::sqrt(dx*dx + dy*dy);

            if (dist < tracking_association_threshold_ && dist < min_dist) {
                min_dist = dist;
                best_match_idx = i;
            }
        }

        if (best_match_idx != -1) {
            double k = tracking_smoothing_factor_;
            track.pose.position.x = (1-k) * track.pose.position.x + k * current_detections[best_match_idx].position.x;
            track.pose.position.y = (1-k) * track.pose.position.y + k * current_detections[best_match_idx].position.y;
            track.pose.position.z = (1-k) * track.pose.position.z + k * current_detections[best_match_idx].position.z;
            track.hits++;
            track.misses = 0;
            track.last_seen = this->get_clock()->now();
            detection_matched[best_match_idx] = true;
        } else {
            track.misses++;
        }
    }

    tracks_.remove_if([this](const TrackedObject& t){ return t.misses > tracking_unseen_threshold_; });

    for (size_t i = 0; i < current_detections.size(); ++i) {
        if (!detection_matched[i]) {
            tracks_.emplace_back(current_detections[i], this->get_clock()->now());
        }
    }

    geometry_msgs::msg::PoseArray final_pose_array;
    final_pose_array.header = msg->header;
    visualization_msgs::msg::MarkerArray final_markers;

    for (const auto& track : tracks_) {
        if (track.hits >= tracking_confirmation_threshold_) {
            final_pose_array.poses.push_back(track.pose);
            
            if (marker_pub_->get_subscription_count() > 0) {
                visualization_msgs::msg::Marker marker;
                marker.header = msg->header;
                marker.ns = "lidar_clusters";
                marker.id = track.id;
                marker.type = visualization_msgs::msg::Marker::CUBE;
                marker.action = visualization_msgs::msg::Marker::ADD;
                marker.pose = track.pose;
                marker.scale.x = 0.3;
                marker.scale.y = 0.3;
                marker.scale.z = 0.5;
                marker.color.r = 1.0f;
                marker.color.g = 0.5f;
                marker.color.b = 0.0f;
                marker.color.a = 0.9f;
                marker.lifetime = rclcpp::Duration::from_seconds(0.5);
                final_markers.markers.push_back(marker);
            }
        }
    }

    pose_pub_->publish(final_pose_array);
    if (marker_pub_->get_subscription_count() > 0) {
        marker_pub_->publish(final_markers);
    }
     RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Tracking %zu objects, publishing %zu", tracks_.size(), final_pose_array.poses.size());
  }

  std::string pointcloud_topic_;
  std::string output_topic_;
  double z_min_{};
  double z_max_{};
  double x_min_{};
  double x_max_{};
  double y_abs_max_{};
  int min_cluster_size_{};
  int max_cluster_size_{};
  double min_width_{};
  double max_width_{};
  double min_height_{};
  double max_height_{};
  double min_depth_{};
  double max_depth_{};

  std::vector<double> zone_distances_;
  std::vector<double> zone_tolerances_;

  // SAC Segmentation parameters
  double sac_distance_threshold_{};
  int sac_max_iterations_{};

  // Tracking parameters
  double tracking_association_threshold_{};
  int tracking_unseen_threshold_{};
  int tracking_confirmation_threshold_{};
  double tracking_smoothing_factor_{};

  std::list<TrackedObject> tracks_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pose_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace cone_perception_cpp

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<cone_perception_cpp::LidarConeClusterNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
