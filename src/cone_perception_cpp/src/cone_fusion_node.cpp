#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <yolo_msg/msg/bounding_box_array.hpp>

#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cctype>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <stdexcept>
#include <limits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace cone_perception_cpp
{

namespace
{
constexpr double kDefaultClusterTimeout = 0.4;
constexpr double kDefaultMinDepth = 0.05;
constexpr double kDefaultMarginPx = 5.0;
constexpr double kDefaultDuplicateDistance = 0.50; // *** was 0.30
constexpr double kDefaultDuplicateTime = 0.25;
constexpr double kDefaultMinConfidence = 0.0;
constexpr std::size_t kDefaultClusterBufferSize = 30;

// *** how close in time detections must be grouped together as "same frame"
constexpr double kDefaultGroupTimeEpsilon = 0.03; // 30ms window

Eigen::Matrix4f parseExtrinsic(const std::string &path)
{
  YAML::Node root = YAML::LoadFile(path);
  std::vector<double> data;

  if (root["T_lidar_to_camera"]) {
    const auto &node = root["T_lidar_to_camera"];
    if (node["data"]) {
      data = node["data"].as<std::vector<double>>();
    } else {
      data = node.as<std::vector<double>>();
    }
  } else if (root["data"]) {
    data = root["data"].as<std::vector<double>>();
  } else if (root["extrinsic"]) {
    data = root["extrinsic"].as<std::vector<double>>();
  } else {
    throw std::runtime_error("Extrinsic YAML missing 'T_lidar_to_camera' or 'data'");
  }

  Eigen::Matrix4f mat = Eigen::Matrix4f::Identity();
  if (data.size() == 16) {
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        mat(r, c) = static_cast<float>(data[r * 4 + c]);
      }
    }
  } else if (data.size() == 12) {
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 4; ++c) {
        mat(r, c) = static_cast<float>(data[r * 4 + c]);
      }
    }
    mat(3, 0) = 0.0f;
    mat(3, 1) = 0.0f;
    mat(3, 2) = 0.0f;
    mat(3, 3) = 1.0f;
  } else {
    throw std::runtime_error("Extrinsic matrix must contain 12 or 16 elements");
  }
  return mat;
}

std::string toLower(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return s;
}

}  // namespace

struct ClusterSnapshot
{
  rclcpp::Time stamp;
  std::vector<Eigen::Vector3f> points;  // lidar frame
};

struct PublishedCone
{
  std::string color;
  Eigen::Vector3f point_lidar;
  rclcpp::Time stamp;
};

// *** pending detection struct for per-camera detections
struct PendingDetection
{
  rclcpp::Time stamp;
  std::string cam;    // "left", "center", "right"
  std::string color;  // "yellow" or "blue"
  Eigen::Vector3f lidar;
};

class ConeFusionNode : public rclcpp::Node
{
public:
  ConeFusionNode()
  : Node("cone_fusion_cpp_node")
  {
    using std::placeholders::_1;

    cluster_topic_ = declare_parameter<std::string>("cluster_topic", "/cone_lidar_clusters");
    output_topic_left_ = declare_parameter<std::string>("output_topic_left", "/cone_3d_positions_left");
    output_topic_right_ = declare_parameter<std::string>("output_topic_right", "/cone_3d_positions_right");

    margin_px_ = declare_parameter<double>("margin_px", kDefaultMarginPx);
    min_depth_m_ = declare_parameter<double>("min_depth", kDefaultMinDepth);
    cluster_timeout_sec_ = declare_parameter<double>("cluster_timeout", kDefaultClusterTimeout);
    duplicate_distance_threshold_ = declare_parameter<double>("duplicate_distance_threshold", kDefaultDuplicateDistance);
    duplicate_time_threshold_ = declare_parameter<double>("duplicate_time_threshold", kDefaultDuplicateTime);
    cluster_buffer_size_ = static_cast<std::size_t>(
      std::max<int>(1, declare_parameter<int>("cluster_buffer_size", static_cast<int>(kDefaultClusterBufferSize))));
    min_confidence_ = declare_parameter<double>("min_detection_confidence", kDefaultMinConfidence);
    allow_cluster_reuse_ = declare_parameter<bool>("allow_cluster_reuse", false);

    group_time_epsilon_sec_ = declare_parameter<double>("group_time_epsilon", kDefaultGroupTimeEpsilon); // ***

    loadCameraConfigurations();
    setupOutputChannels();

    cluster_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
      cluster_topic_, rclcpp::QoS(10).best_effort(),
      std::bind(&ConeFusionNode::onClusters, this, _1));

    // *** timer to publish merged results
    publish_timer_ = create_wall_timer(
      std::chrono::milliseconds(20),  // 50 Hz
      std::bind(&ConeFusionNode::flushAndPublishBatch, this));

    RCLCPP_INFO(get_logger(), "ConeFusionNode initialized. cameras=%zu", cameras_.size());
  }

private:
  struct CameraConfig
  {
    std::string name;
    std::string detections_topic;
    std::string camera_info_topic;
    std::string extrinsic_path;
    std::set<std::string> allowed_colors;
    std::string force_color;
    std::string frame_id_override;

    rclcpp::Subscription<yolo_msg::msg::BoundingBoxArray>::SharedPtr detections_sub;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub;

    Eigen::Matrix4f T_lidar_to_cam {Eigen::Matrix4f::Identity()};
    Eigen::Matrix4f T_cam_to_lidar {Eigen::Matrix4f::Identity()};

    mutable std::mutex mutex;
    bool intrinsics_ready {false};
    double fx {0.0};
    double fy {0.0};
    double cx {0.0};
    double cy {0.0};
    std::string frame_id;
  };

  using CameraConfigPtr = std::shared_ptr<CameraConfig>;

  struct OutputChannel
  {
    std::string name;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr publisher;
    CameraConfigPtr target_camera;
  };

  void loadCameraConfigurations()
  {
    const std::vector<std::string> camera_names = {"left", "center", "right"};

    for (const auto &name : camera_names) {
      CameraConfigPtr cam = std::make_shared<CameraConfig>();
      cam->name = name;

      std::string prefix = name + ".";
      cam->detections_topic = declare_parameter<std::string>(
        prefix + "detections_topic",
        defaultDetectionsTopic(name));
      cam->camera_info_topic = declare_parameter<std::string>(
        prefix + "camera_info_topic",
        defaultCameraInfoTopic(name));
      cam->extrinsic_path = declare_parameter<std::string>(
        prefix + "extrinsic_path",
        defaultExtrinsicPath(name));
      cam->frame_id_override = declare_parameter<std::string>(
        prefix + "frame_id_override", "");
      cam->force_color = toLower(declare_parameter<std::string>(
        prefix + "force_color", ""));

      auto allowed_default = defaultAllowedColors(name);
      auto allowed_vec = declare_parameter<std::vector<std::string>>(
        prefix + "allowed_colors", allowed_default);
      for (auto &color : allowed_vec) {
        cam->allowed_colors.insert(toLower(color));
      }

      if (cam->extrinsic_path.empty()) {
        RCLCPP_ERROR(get_logger(), "[%s] extrinsic_path parameter is empty", name.c_str());
        throw std::runtime_error("Missing extrinsic path for camera " + name);
      }
      try {
        cam->T_lidar_to_cam = parseExtrinsic(cam->extrinsic_path);
        cam->T_cam_to_lidar = cam->T_lidar_to_cam.inverse();
      } catch (const std::exception &ex) {
        RCLCPP_ERROR(get_logger(), "[%s] failed to load extrinsic: %s", name.c_str(), ex.what());
        throw;
      }

      cam->detections_sub = create_subscription<yolo_msg::msg::BoundingBoxArray>(
        cam->detections_topic, rclcpp::SensorDataQoS(),
        [this, cam](const yolo_msg::msg::BoundingBoxArray::SharedPtr msg) {
          this->onDetections(cam, msg);
        });

      cam->camera_info_sub = create_subscription<sensor_msgs::msg::CameraInfo>(
        cam->camera_info_topic, rclcpp::QoS(10),
        [cam, this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(cam->mutex);
          if (msg->k.size() >= 9) {
            cam->fx = msg->k[0];
            cam->fy = msg->k[4];
            cam->cx = msg->k[2];
            cam->cy = msg->k[5];
            cam->intrinsics_ready = true;
            cam->frame_id = msg->header.frame_id;
          }
        });

      cameras_.push_back(cam);
      camera_lookup_[name] = cam;
    }

    if (camera_lookup_.count("left") == 0 || camera_lookup_.count("right") == 0) {
      throw std::runtime_error("Both left and right camera configurations are required");
    }
  }

  void setupOutputChannels()
  {
    OutputChannel left_channel;
    left_channel.name = "left";
    left_channel.publisher = create_publisher<geometry_msgs::msg::PointStamped>(output_topic_left_, 10);
    left_channel.target_camera = camera_lookup_.at("left");

    OutputChannel right_channel;
    right_channel.name = "right";
    right_channel.publisher = create_publisher<geometry_msgs::msg::PointStamped>(output_topic_right_, 10);
    right_channel.target_camera = camera_lookup_.at("right");

    output_channels_["yellow"] = std::move(left_channel);
    output_channels_["blue"] = std::move(right_channel);
  }

  static std::string defaultDetectionsTopic(const std::string &name)
  {
    return "/cone_detections_2d_" + name;
  }

  static std::string defaultCameraInfoTopic(const std::string &name)
  {
    return "/camera/" + name + "/camera_info";
  }

  static std::string defaultExtrinsicPath(const std::string &name)
  {
    if (name == "left" || name == "right") {
      return "";
    }
    return "";
  }

  static std::vector<std::string> defaultAllowedColors(const std::string &name)
  {
    if (name == "left") {
      return {"yellow"};
    }
    if (name == "right") {
      return {"blue"};
    }
    return {"yellow", "blue"};  // center
  }

  void onClusters(const geometry_msgs::msg::PoseArray::SharedPtr msg)
  {
    ClusterSnapshot snapshot;
    snapshot.stamp = rclcpp::Time(msg->header.stamp);
    snapshot.points.reserve(msg->poses.size());
    for (const auto &pose : msg->poses) {
      snapshot.points.emplace_back(
        static_cast<float>(pose.position.x),
        static_cast<float>(pose.position.y),
        static_cast<float>(pose.position.z));
    }

    std::lock_guard<std::mutex> lock(cluster_mutex_);
    cluster_buffer_.push_back(std::move(snapshot));
    while (cluster_buffer_.size() > cluster_buffer_size_) {
      cluster_buffer_.pop_front();
    }
  }

  void onDetections(
    const CameraConfigPtr &camera,
    const yolo_msg::msg::BoundingBoxArray::SharedPtr msg)
  {
    if (!camera) {
      return;
    }

    double fx = 0.0, fy = 0.0, cx_i = 0.0, cy_i = 0.0;
    {
      std::lock_guard<std::mutex> lock(camera->mutex);
      if (!camera->intrinsics_ready) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "[%s] CameraInfo not received yet; skipping detections.", camera->name.c_str());
        return;
      }
      fx = camera->fx;
      fy = camera->fy;
      cx_i = camera->cx;
      cy_i = camera->cy;
    }

    ClusterSnapshot snapshot;
    if (!lookupClusterSnapshot(rclcpp::Time(msg->header.stamp), snapshot)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "[%s] No LiDAR clusters available for detection stamp.", camera->name.c_str());
      return;
    }

    std::vector<bool> cluster_used(snapshot.points.size(), false);

    for (const auto &bbox_msg : msg->boxes) {
      const double score = static_cast<double>(bbox_msg.confidence);
      if (score < min_confidence_) {
        continue;
      }

      std::string raw_color = toLower(bbox_msg.class_name);
      std::string color = camera->force_color.empty() ? raw_color : camera->force_color;

      if (!camera->allowed_colors.empty() && camera->allowed_colors.count(color) == 0) {
        continue;
      }

      const double cx_box = static_cast<double>(bbox_msg.center_x);
      const double cy_box = static_cast<double>(bbox_msg.center_y);
      const double width  = static_cast<double>(bbox_msg.width);
      const double height = static_cast<double>(bbox_msg.height);

      const double x_min = cx_box - width * 0.5 - margin_px_;
      const double x_max = cx_box + width * 0.5 + margin_px_;
      const double y_min = cy_box - height * 0.5 - margin_px_;
      const double y_max = cy_box + height * 0.5 + margin_px_;

      bool matched = false;
      double best_depth = std::numeric_limits<double>::max();
      Eigen::Vector3f best_lidar = Eigen::Vector3f::Zero();
      std::size_t best_index = 0;

      for (std::size_t i = 0; i < snapshot.points.size(); ++i) {
        if (!allow_cluster_reuse_ && cluster_used[i]) {
          continue;
        }

        Eigen::Vector4f lidar_pt(snapshot.points[i].x(), snapshot.points[i].y(), snapshot.points[i].z(), 1.0f);
        Eigen::Vector4f cam_pt = camera->T_lidar_to_cam * lidar_pt;
        if (cam_pt.z() <= static_cast<float>(min_depth_m_)) {
          continue;
        }

        double u = fx * static_cast<double>(cam_pt.x()) / static_cast<double>(cam_pt.z()) + cx_i;
        double v = fy * static_cast<double>(cam_pt.y()) / static_cast<double>(cam_pt.z()) + cy_i;

        if (u < x_min || u > x_max || v < y_min || v > y_max) {
          continue;
        }

        const double depth = static_cast<double>(cam_pt.z());
        if (depth < best_depth) {
          best_depth = depth;
          best_lidar = snapshot.points[i];
          best_index = i;
          matched = true;
        }
      }

      if (!matched) {
        continue;
      }

      if (!allow_cluster_reuse_) {
        cluster_used[best_index] = true;
      }

      // side consistency filter: yellow -> y>=0 (left side), blue -> y<=0 (right side)
      if (color == "yellow" && best_lidar.y() < 0.0f) {
        continue;
      }
      if (color == "blue" && best_lidar.y() > 0.0f) {
        continue;
      }

      // *** store to pending_ instead of publishing immediately
      PendingDetection det;
      det.stamp = rclcpp::Time(msg->header.stamp);
      det.cam = camera->name;   // "left","center","right"
      det.color = color;        // "yellow"/"blue"
      det.lidar = best_lidar;
      {
        std::lock_guard<std::mutex> lk(pending_mutex_);
        pending_.push_back(det);
      }
    }
  }

  bool lookupClusterSnapshot(const rclcpp::Time &stamp, ClusterSnapshot &snapshot)
  {
    std::lock_guard<std::mutex> lock(cluster_mutex_);
    if (cluster_buffer_.empty()) {
      return false;
    }

    double best_delta = std::numeric_limits<double>::max();
    std::size_t best_index = cluster_buffer_.size();

    for (std::size_t i = 0; i < cluster_buffer_.size(); ++i) {
      double dt = std::fabs((stamp - cluster_buffer_[i].stamp).seconds());
      if (dt < best_delta) {
        best_delta = dt;
        best_index = i;
      }
    }

    if (best_index == cluster_buffer_.size() || best_delta > cluster_timeout_sec_) {
      return false;
    }

    snapshot = cluster_buffer_[best_index];
    return true;
  }

  // *** batch merge + publish
  void flushAndPublishBatch()
  {
    std::vector<PendingDetection> batch;

    rclcpp::Time ref_stamp;
    {
      std::lock_guard<std::mutex> lk(pending_mutex_);
      if (pending_.empty()) {
        return;
      }

      // 1) pick the most recent stamp as reference
      ref_stamp = pending_.back().stamp;

      // 2) pop all detections that are "close in time" to ref_stamp into batch
      auto it = pending_.begin();
      while (it != pending_.end()) {
        double dt = std::fabs((ref_stamp - it->stamp).seconds());
        if (dt <= group_time_epsilon_sec_) {
          batch.push_back(*it);
          it = pending_.erase(it);
        } else {
          ++it;
        }
      }
    }

    if (batch.empty()) {
        return;
    }

    // 3) split batch by color+camera
    std::vector<Eigen::Vector3f> left_from_leftcam;
    std::vector<Eigen::Vector3f> left_from_center;
    std::vector<Eigen::Vector3f> right_from_rightcam;
    std::vector<Eigen::Vector3f> right_from_center;

    for (const auto &det : batch) {
      if (det.color == "yellow") {
        if (det.cam == "left") {
          left_from_leftcam.push_back(det.lidar);
        } else if (det.cam == "center") {
          left_from_center.push_back(det.lidar);
        }
      } else if (det.color == "blue") {
        if (det.cam == "right") {
          right_from_rightcam.push_back(det.lidar);
        } else if (det.cam == "center") {
          right_from_center.push_back(det.lidar);
        }
      }
    }

    // 4) merge rule: left/right cam wins; center only fills gaps
    double merge_thresh = duplicate_distance_threshold_;

    std::vector<Eigen::Vector3f> final_left = left_from_leftcam;
    for (const auto &c : left_from_center) {
      bool dup = false;
      for (const auto &l : left_from_leftcam) {
        if ((c - l).norm() < merge_thresh) {
          dup = true;
          break;
        }
      }
      if (!dup) {
        final_left.push_back(c);
      }
    }

    std::vector<Eigen::Vector3f> final_right = right_from_rightcam;
    for (const auto &c : right_from_center) {
      bool dup = false;
      for (const auto &r : right_from_rightcam) {
        if ((c - r).norm() < merge_thresh) {
          dup = true;
          break;
        }
      }
      if (!dup) {
        final_right.push_back(c);
      }
    }

    // 5) publish merged sets as individual cones
    //    also recordRecent() list for duplicate suppression across batches
    for (const auto &pt : final_left) {
      if (!isDuplicate("yellow", pt, ref_stamp)) {
        publishCone("yellow", pt, ref_stamp);
        recordRecent("yellow", pt, ref_stamp);
      }
    }
    for (const auto &pt : final_right) {
      if (!isDuplicate("blue", pt, ref_stamp)) {
        publishCone("blue", pt, ref_stamp);
        recordRecent("blue", pt, ref_stamp);
      }
    }
  }

  bool isDuplicate(const std::string &color, const Eigen::Vector3f &point_lidar, const rclcpp::Time &stamp)
  {
    std::lock_guard<std::mutex> lock(recent_mutex_);
    const double max_age = duplicate_time_threshold_;
    while (!recent_cones_.empty()) {
      const auto &front = recent_cones_.front();
      double age = (stamp - front.stamp).seconds();
      if (age <= max_age) {
        break;
      }
      recent_cones_.pop_front();
    }

    for (const auto &entry : recent_cones_) {
      if (entry.color != color) {
        continue;
      }
      double dist = (entry.point_lidar - point_lidar).norm();
      if (dist <= duplicate_distance_threshold_) {
        return true;
      }
    }
    return false;
  }

  void recordRecent(const std::string &color, const Eigen::Vector3f &point_lidar, const rclcpp::Time &stamp)
  {
    std::lock_guard<std::mutex> lock(recent_mutex_);
    recent_cones_.push_back(PublishedCone{color, point_lidar, stamp});
  }

  void publishCone(const std::string &color, const Eigen::Vector3f &point_lidar, const rclcpp::Time &stamp)
  {
    auto channel_it = output_channels_.find(color);
    if (channel_it == output_channels_.end()) {
      return;
    }
    OutputChannel &channel = channel_it->second;
    if (!channel.target_camera) {
      return;
    }

    // transform lidar -> that side's target_camera frame
    Eigen::Vector4f lidar_h(point_lidar.x(), point_lidar.y(), point_lidar.z(), 1.0f);
    Eigen::Vector4f target_cam_h = channel.target_camera->T_lidar_to_cam * lidar_h;

    geometry_msgs::msg::PointStamped msg;
    msg.header.stamp = stamp;
    {
      std::lock_guard<std::mutex> lock(channel.target_camera->mutex);
      std::string frame = !channel.target_camera->frame_id_override.empty()
        ? channel.target_camera->frame_id_override
        : channel.target_camera->frame_id;
      if (frame.empty()) {
        frame = channel.target_camera->name + "_optical";
      }
      msg.header.frame_id = frame;
    }
    msg.point.x = static_cast<double>(target_cam_h.x());
    msg.point.y = static_cast<double>(target_cam_h.y());
    msg.point.z = static_cast<double>(target_cam_h.z());
    channel.publisher->publish(msg);
  }

  // --- members ---

  std::string cluster_topic_;
  std::string output_topic_left_;
  std::string output_topic_right_;

  double margin_px_{kDefaultMarginPx};
  double min_depth_m_{kDefaultMinDepth};
  double cluster_timeout_sec_{kDefaultClusterTimeout};
  double duplicate_distance_threshold_{kDefaultDuplicateDistance};
  double duplicate_time_threshold_{kDefaultDuplicateTime};
  double min_confidence_{kDefaultMinConfidence};
  bool allow_cluster_reuse_{false};
  std::size_t cluster_buffer_size_{kDefaultClusterBufferSize};

  double group_time_epsilon_sec_{kDefaultGroupTimeEpsilon}; // ***

  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr cluster_sub_;

  std::vector<CameraConfigPtr> cameras_;
  std::unordered_map<std::string, CameraConfigPtr> camera_lookup_;

  std::unordered_map<std::string, OutputChannel> output_channels_;

  std::mutex cluster_mutex_;
  std::deque<ClusterSnapshot> cluster_buffer_;

  std::mutex recent_mutex_;
  std::deque<PublishedCone> recent_cones_;

  // *** pending detections for batch fusion
  std::mutex pending_mutex_;
  std::vector<PendingDetection> pending_;

  // *** periodic timer to flush and publish
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace cone_perception_cpp

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<cone_perception_cpp::ConeFusionNode>();
    rclcpp::spin(node);
  } catch (const std::exception &ex) {
    RCLCPP_FATAL(rclcpp::get_logger("cone_fusion_cpp_node"), "Exception: %s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

