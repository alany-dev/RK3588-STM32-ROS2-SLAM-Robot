// camera_node.cpp — 通用彩色相机节点 (自研 V4L2，UVC / MIPI 通用)
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "robot_camera/convert.hpp"
#include "robot_camera/v4l2_capture.hpp"

namespace
{
// 有界 poll 使析构不必等待原来的 2 秒超时。
constexpr int kReadTimeoutMs = 200;
constexpr int kMaxConsecutiveErrors = 10;
constexpr double kDefaultErrorRetryDelay = 1.0;
constexpr double kMaxErrorRetryDelay = 60.0;
}  // namespace

class CameraNode : public rclcpp::Node
{
public:
  explicit CameraNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions())
  : rclcpp::Node("camera", opts)
  {
    video_device_ = declare_parameter<std::string>("video_device", "");
    pixel_format_ = declare_parameter<std::string>("pixel_format", "");
    const auto requested_width = declare_parameter<int64_t>("image_width", 640);
    const auto requested_height = declare_parameter<int64_t>("image_height", 480);
    if (requested_width <= 0 || requested_height <= 0 ||
      requested_width > std::numeric_limits<int>::max() ||
      requested_height > std::numeric_limits<int>::max())
    {
      throw std::invalid_argument("image_width/image_height 必须是正数且不超 int 范围");
    }
    width_ = static_cast<int>(requested_width);
    height_ = static_cast<int>(requested_height);
    framerate_ = declare_parameter<double>("framerate", 30.0);
    frame_id_ = declare_parameter<std::string>("camera_frame_id", "mix415_optical_frame");
    image_topic_ = declare_parameter<std::string>("image_topic", "camera/image_raw");
    info_topic_ = declare_parameter<std::string>("camera_info_topic", "camera/camera_info");
    publish_camera_info_ = declare_parameter<bool>("publish_camera_info", true);
    const double requested_error_retry_delay = declare_parameter<double>(
      "error_retry_delay", kDefaultErrorRetryDelay);
    if (!std::isfinite(requested_error_retry_delay) || requested_error_retry_delay < 0.0 ||
      requested_error_retry_delay > kMaxErrorRetryDelay)
    {
      RCLCPP_WARN(
        get_logger(),
        "error_retry_delay 参数值 %.3f 无效（要求有限且在 [0, %.0f] 秒范围内），使用默认值 %.1f 秒",
        requested_error_retry_delay, kMaxErrorRetryDelay, kDefaultErrorRetryDelay);
      error_retry_delay_ = kDefaultErrorRetryDelay;
    } else {
      error_retry_delay_ = requested_error_retry_delay;
    }

    fx_ = declare_parameter<double>("camera_fx", 0.0);
    fy_ = declare_parameter<double>("camera_fy", 0.0);
    cx_ = declare_parameter<double>("camera_cx", 0.0);
    cy_ = declare_parameter<double>("camera_cy", 0.0);
    has_intrinsics_ = std::isfinite(fx_) && std::isfinite(fy_) && fx_ > 0.0 && fy_ > 0.0 &&
      std::isfinite(cx_) && std::isfinite(cy_);

    image_pub_ = create_publisher<sensor_msgs::msg::Image>(image_topic_, rclcpp::SensorDataQoS());
    if (publish_camera_info_) {
      info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(
        info_topic_, rclcpp::SensorDataQoS());
    }
    updateCameraInfo(static_cast<uint32_t>(width_), static_cast<uint32_t>(height_));
    if (!has_intrinsics_) {
      RCLCPP_WARN(
        get_logger(), "未提供完整有效内参，按 90° FOV 估计，并随实际输出分辨率缩放");
    }

    if (!openCamera()) {
      RCLCPP_ERROR(get_logger(), "首次打开相机失败，后台每 %.1f s 重试", error_retry_delay_);
    }
    running_ = true;
    thread_ = std::thread(&CameraNode::captureLoop, this);
  }

  ~CameraNode() override
  {
    running_ = false;
    // readFrame 的 poll 有 200 ms 上限，重试睡眠也分段检查 running_。
    if (thread_.joinable()) thread_.join();
    capture_.close();
  }

private:
  bool resolveDevice(std::string & device)
  {
    if (!video_device_.empty()) {
      device = video_device_;
      return true;
    }
    const auto devices = robot_camera::V4L2Capture::listCaptureDevices();
    if (devices.empty()) {
      RCLCPP_ERROR(get_logger(), "未找到可用的 V4L2 采集设备 (/dev/video*)");
      return false;
    }
    device = devices.front();
    if (devices.size() > 1) {
      std::string all;
      for (const auto & d : devices) all += d + " ";
      RCLCPP_INFO(
        get_logger(), "检测到多个采集设备 [%s]，使用 %s（可用 video_device 参数指定）",
        all.c_str(), device.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "自动选中采集设备 %s", device.c_str());
    }
    return true;
  }

  void updateCameraInfo(uint32_t width, uint32_t height)
  {
    const double sx = static_cast<double>(width) / width_;
    const double sy = static_cast<double>(height) / height_;
    const double fx = has_intrinsics_ ? fx_ * sx : width / 2.0;
    const double fy = has_intrinsics_ ? fy_ * sy : height / 2.0;
    // 以像素中心约定缩放主点，而不是只改 CameraInfo 的 width/height。
    const double cx = has_intrinsics_ ? (cx_ + 0.5) * sx - 0.5 : width / 2.0 - 0.5;
    const double cy = has_intrinsics_ ? (cy_ + 0.5) * sy - 0.5 : height / 2.0 - 0.5;

    camera_info_.header.frame_id = frame_id_;
    camera_info_.width = width;
    camera_info_.height = height;
    camera_info_.distortion_model = "plumb_bob";
    camera_info_.d = {0.0, 0.0, 0.0, 0.0, 0.0};
    camera_info_.k = std::array<double, 9>{fx, 0.0, cx, 0.0, fy, 0.0, cy, 0.0, 1.0};
    camera_info_.r = std::array<double, 9>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    camera_info_.p = std::array<double, 12>{fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
  }

  bool openCamera()
  {
    std::string device;
    if (!resolveDevice(device)) return false;
    uint32_t fourcc = 0;
    if (!pixel_format_.empty()) {
      fourcc = robot_camera::V4L2Capture::parseFormat(pixel_format_);
      if (fourcc == 0) {
        RCLCPP_ERROR(
          get_logger(), "未知像素格式 '%s' (支持 YUYV/UYVY/MJPG/RGB24/BGR24/GREY/NV12/NV21/NV16/NV61/I420/YV12)",
          pixel_format_.c_str());
        return false;
      }
    }

    std::string error;
    if (!capture_.open(
        device, static_cast<uint32_t>(width_), static_cast<uint32_t>(height_),
        fourcc, framerate_, error))
    {
      RCLCPP_ERROR(get_logger(), "打开相机失败: %s", error.c_str());
      return false;
    }
    if (capture_.width() != static_cast<uint32_t>(width_) ||
      capture_.height() != static_cast<uint32_t>(height_))
    {
      RCLCPP_WARN(
        get_logger(), "驱动将分辨率从 %dx%d 调整为 %ux%u，CameraInfo 内参已同步缩放",
        width_, height_, capture_.width(), capture_.height());
    }
    if (!robot_camera::isFormatSupported(capture_.pixelFormat())) {
      RCLCPP_ERROR(
        get_logger(), "驱动给出的像素格式 %s 不受支持，设备可用格式: %s",
        robot_camera::V4L2Capture::formatName(capture_.pixelFormat()).c_str(),
        robot_camera::V4L2Capture::supportedFormats(device).c_str());
      capture_.close();
      return false;
    }
    if (!capture_.start(error)) {
      RCLCPP_ERROR(get_logger(), "启动取流失败: %s", error.c_str());
      capture_.close();
      return false;
    }
    updateCameraInfo(capture_.width(), capture_.height());
    RCLCPP_INFO(
      get_logger(), "相机就绪: %s %ux%u %s @%.0ffps -> %s",
      capture_.device().c_str(), capture_.width(), capture_.height(),
      robot_camera::V4L2Capture::formatName(capture_.pixelFormat()).c_str(),
      framerate_, image_topic_.c_str());
    return true;
  }

  void recordFailure()
  {
    if (++consecutive_errors_ < kMaxConsecutiveErrors) return;
    RCLCPP_ERROR(get_logger(), "连续 %d 次采集/转换/归还缓冲区失败，重新打开相机",
      consecutive_errors_);
    consecutive_errors_ = 0;
    capture_.close();
  }

  rclcpp::Time frameStamp(const robot_camera::Frame & frame, const rclcpp::Time & fallback)
  {
    if (!frame.timestamp_valid ||
      frame.timestamp_ns > static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
    {
      return fallback;
    }
    // V4L2 默认使用 CLOCK_MONOTONIC；以当前两个时钟的差映射到节点 ROS 时钟。
    const auto mono_now = std::chrono::steady_clock::now().time_since_epoch();
    const auto mono_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(mono_now).count();
    const int64_t offset = fallback.nanoseconds() - mono_ns;
    const int64_t capture_ns = static_cast<int64_t>(frame.timestamp_ns);
    if ((offset > 0 && capture_ns > std::numeric_limits<int64_t>::max() - offset) ||
      (offset < 0 && capture_ns < std::numeric_limits<int64_t>::min() - offset))
    {
      return fallback;
    }
    const int64_t ros_ns = capture_ns + offset;
    return ros_ns >= 0 ? rclcpp::Time(ros_ns) : fallback;
  }

  void captureLoop()
  {
    while (running_ && rclcpp::ok()) {
      if (!capture_.isStreaming() && !retryOpen()) continue;

      robot_camera::Frame frame;
      std::string error;
      if (!capture_.readFrame(frame, kReadTimeoutMs, error)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "取帧失败: %s", error.c_str());
        recordFailure();
        continue;
      }

      uint32_t out_w = capture_.width();
      uint32_t out_h = capture_.height();
      if (!robot_camera::convertToRgb8(
          capture_.pixelFormat(), frame.data, frame.size, capture_.width(),
          capture_.height(), capture_.bytesPerLine(), rgb_buf_, out_w, out_h, error))
      {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000, "格式转换失败: %s", error.c_str());
        recordFailure();
        std::string requeue_error;
        if (!capture_.requeue(frame, requeue_error)) {
          RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 2000, "归还缓冲区失败: %s", requeue_error.c_str());
          recordFailure();
        }
        continue;
      }

      const auto receive_time = now();
      publish(out_w, out_h, frameStamp(frame, receive_time));
      if (!capture_.requeue(frame, error)) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000, "归还缓冲区失败: %s", error.c_str());
        recordFailure();
        continue;
      }
      // 只有转换、发布和 QBUF 全成功才清零恢复计数。
      consecutive_errors_ = 0;
    }
  }

  void publish(uint32_t w, uint32_t h, const rclcpp::Time & stamp)
  {
    sensor_msgs::msg::Image msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id_;
    msg.height = h;
    msg.width = w;
    msg.encoding = "rgb8";
    msg.is_bigendian = false;
    msg.step = w * 3;
    msg.data = rgb_buf_;
    image_pub_->publish(msg);

    if (info_pub_) {
      updateCameraInfo(w, h);
      camera_info_.header.stamp = stamp;
      info_pub_->publish(camera_info_);
    }
  }

  bool retryOpen()
  {
    const auto now_tp = std::chrono::steady_clock::now();
    const auto elapsed = std::chrono::duration<double>(now_tp - last_open_attempt_);
    if (elapsed.count() < error_retry_delay_) {
      for (int i = 0; i < 10 && running_ && rclcpp::ok(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      return false;
    }
    last_open_attempt_ = now_tp;
    RCLCPP_INFO(get_logger(), "尝试打开相机 ...");
    return openCamera();
  }

  robot_camera::V4L2Capture capture_;
  std::vector<uint8_t> rgb_buf_;
  std::string video_device_, pixel_format_, image_topic_, info_topic_, frame_id_;
  int width_ = 640;
  int height_ = 480;
  double framerate_ = 30.0;
  double fx_ = 0.0, fy_ = 0.0, cx_ = 0.0, cy_ = 0.0;
  bool publish_camera_info_ = true;
  bool has_intrinsics_ = false;
  double error_retry_delay_ = 1.0;
  int consecutive_errors_ = 0;
  std::chrono::steady_clock::time_point last_open_attempt_{};
  sensor_msgs::msg::CameraInfo camera_info_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  std::atomic<bool> running_{false};
  std::thread thread_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<CameraNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("camera"), "相机节点异常退出: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
