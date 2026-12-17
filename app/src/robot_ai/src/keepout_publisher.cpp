// Project detections into a registered depth camera frame for optional Nav2 use.
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <rclcpp/rclcpp.hpp>
#include <rmw/qos_profiles.h>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "robot_ai/depth_projection.hpp"

class ObstaclePublisher : public rclcpp::Node {
  using DetectionArray = vision_msgs::msg::Detection2DArray;
  using ColorImage = sensor_msgs::msg::Image;
  using DepthImage = sensor_msgs::msg::Image;
  using CameraInfo = sensor_msgs::msg::CameraInfo;
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
    DetectionArray, ColorImage, DepthImage, CameraInfo>;
  static constexpr double kMaxSyncSlopSec = 0.05;

public:
  explicit ObstaclePublisher(const rclcpp::NodeOptions& opts = rclcpp::NodeOptions())
    : rclcpp::Node("obstacle_publisher", opts)
  {
    image_topic_ = declare_parameter("image_topic", "/camera/color/image_raw");
    depth_topic_ = declare_parameter("depth_topic", "/depth/image_raw");
    camera_info_topic_ = declare_parameter("camera_info_topic", "/depth/camera_info");
    depth_registered_ = declare_parameter("depth_registered", false);

    detections_sub_.subscribe(this, "/detections", rmw_qos_profile_sensor_data);
    color_sub_.subscribe(this, image_topic_, rmw_qos_profile_sensor_data);
    depth_sub_.subscribe(this, depth_topic_, rmw_qos_profile_sensor_data);
    camera_info_sub_.subscribe(this, camera_info_topic_, rmw_qos_profile_sensor_data);
    synchronizer_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
      SyncPolicy(10), detections_sub_, color_sub_, depth_sub_, camera_info_sub_);
    synchronizer_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(kMaxSyncSlopSec));
    synchronizer_->registerCallback(std::bind(
      &ObstaclePublisher::on_synchronized, this,
      std::placeholders::_1, std::placeholders::_2,
      std::placeholders::_3, std::placeholders::_4));

    pub_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>("/detection_obstacles", 10);
    if (!depth_registered_) {
      RCLCPP_WARN(get_logger(),
        "Depth obstacle projection is disabled: set depth_registered=true only when depth is aligned to the detection image");
    }
  }

private:
  void on_synchronized(const DetectionArray::ConstSharedPtr& detections,
                       const ColorImage::ConstSharedPtr& color,
                       const DepthImage::ConstSharedPtr& depth,
                       const CameraInfo::ConstSharedPtr& camera_info) {
    const auto& image_header = depth->header;
    const auto& info_header = camera_info->header;
    if (!robot_ai::synchronized_registered_depth(
          depth_registered_, detections->header.frame_id, color->header.frame_id,
          image_header.frame_id, info_header.frame_id,
          rclcpp::Time(detections->header.stamp).nanoseconds(),
          rclcpp::Time(color->header.stamp).nanoseconds(),
          rclcpp::Time(image_header.stamp).nanoseconds(),
          rclcpp::Time(info_header.stamp).nanoseconds(),
          color->width, color->height, depth->width, depth->height,
          camera_info->width, camera_info->height, kMaxSyncSlopSec)) {
      if (depth_registered_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Skipping depth projection: require synchronized detections, matching registered image/depth/CameraInfo frames and dimensions");
      }
      return;
    }

    const robot_ai::DepthImageView depth_view{
      depth->width, depth->height, depth->step, depth->encoding,
      depth->is_bigendian != 0, depth->data.data(), depth->data.size()};
    if (!robot_ai::valid_depth_layout(depth_view)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Skipping depth projection: unsupported encoding or invalid image step/data bounds");
      return;
    }

    std::vector<robot_ai::Point3f> points;
    points.reserve(detections->detections.size());
    for (const auto& detection : detections->detections) {
      if (detection.results.empty()) {
        continue;
      }
      const double u = detection.bbox.center.position.x;
      const double v = detection.bbox.center.position.y;
      if (!std::isfinite(u) || !std::isfinite(v) || u < 0.0 || v < 0.0 ||
          u >= depth->width || v >= depth->height) {
        continue;
      }
      float distance = 0.0f;
      if (!robot_ai::median_depth_in_window(
            depth_view, static_cast<int>(std::lround(u)), static_cast<int>(std::lround(v)), &distance)) {
        continue;
      }
      robot_ai::Point3f point{};
      if (robot_ai::project_pixel(u, v, distance, camera_info->k, camera_info->d,
                                  camera_info->distortion_model, &point)) {
        points.push_back(point);
      }
    }
    if (points.empty()) {
      return;
    }

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = depth->header;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(points.size());
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(3,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    for (const auto& point : points) {
      *x = point.x;
      *y = point.y;
      *z = point.z;
      ++x;
      ++y;
      ++z;
    }
    pub_cloud_->publish(cloud);
  }

  std::string image_topic_;
  std::string depth_topic_;
  std::string camera_info_topic_;
  bool depth_registered_ = false;
  message_filters::Subscriber<DetectionArray> detections_sub_;
  message_filters::Subscriber<ColorImage> color_sub_;
  message_filters::Subscriber<DepthImage> depth_sub_;
  message_filters::Subscriber<CameraInfo> camera_info_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> synchronizer_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstaclePublisher>());
  rclcpp::shutdown();
  return 0;
}
