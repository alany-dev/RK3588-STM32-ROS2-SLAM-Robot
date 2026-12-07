// camera_node.cpp — 通用彩色相机节点 (自研 V4L2，UVC / MIPI 通用)
//
// 同一份代码同时适用于：
//   - USB 免驱 (UVC) 相机    : /dev/video0..N，YUYV / MJPG
//   - MIPI CSI-2 摄像头      : 由内核驱动暴露为 /dev/videoN，NV12 / NV16 / I420
//
// 发布 (默认):
//   /camera/image_raw    sensor_msgs/Image      rgb8
//   /camera/camera_info  sensor_msgs/CameraInfo
//
// 采集在独立线程里阻塞取帧，避免占用 executor。
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "robot_camera/convert.hpp"
#include "robot_camera/v4l2_capture.hpp"

namespace
{

constexpr int kReadTimeoutMs = 2000;
constexpr int kMaxConsecutiveErrors = 10;

}  // namespace

class CameraNode : public rclcpp::Node
{
public:
  explicit CameraNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions())
  : rclcpp::Node("camera", opts)
  {
    video_device_ = declare_parameter<std::string>("video_device", "");
    pixel_format_ = declare_parameter<std::string>("pixel_format", "");
    // 用 int64_t 声明：rclcpp 的 ParameterValue 只认 int64_t/double/bool/string。
    width_ = static_cast<int>(declare_parameter<int64_t>("image_width", 640));
    height_ = static_cast<int>(declare_parameter<int64_t>("image_height", 480));
    framerate_ = declare_parameter<double>("framerate", 30.0);
    frame_id_ = declare_parameter<std::string>("camera_frame_id", "camera_optical_frame");
    image_topic_ = declare_parameter<std::string>("image_topic", "camera/image_raw");
    info_topic_ = declare_parameter<std::string>("camera_info_topic", "camera/camera_info");
    publish_camera_info_ = declare_parameter<bool>("publish_camera_info", true);
    error_retry_delay_ = declare_parameter<double>("error_retry_delay", 1.0);

    const auto fx = declare_parameter<double>("camera_fx", 0.0);
    const auto fy = declare_parameter<double>("camera_fy", 0.0);
    const auto cx = declare_parameter<double>("camera_cx", 0.0);
    const auto cy = declare_parameter<double>("camera_cy", 0.0);
    has_intrinsics_ = fx > 0.0 && fy > 0.0;

    image_pub_ = create_publisher<sensor_msgs::msg::Image>(
      image_topic_, rclcpp::SensorDataQoS());
    if (publish_camera_info_) {
      info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(
        info_topic_, rclcpp::SensorDataQoS());
    }

    // 未标定时按 90° 水平 FOV 估一个合理内参，避免下游拿到全零矩阵。
    const double fx_default = width_ / 2.0;
    const double fy_default = fx_default;
    const double cx_default = width_ / 2.0 - 0.5;
    const double cy_default = height_ / 2.0 - 0.5;

    camera_info_.header.frame_id = frame_id_;
    camera_info_.width = static_cast<uint32_t>(width_);
    camera_info_.height = static_cast<uint32_t>(height_);
    camera_info_.distortion_model = "plumb_bob";
    camera_info_.d = {0.0, 0.0, 0.0, 0.0, 0.0};
    camera_info_.k = {
      fx > 0.0 ? fx : fx_default, 0.0, cx > 0.0 ? cx : cx_default,
      0.0, fy > 0.0 ? fy : fy_default, cy > 0.0 ? cy : cy_default,
      0.0, 0.0, 1.0};
    camera_info_.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    camera_info_.p = {
      camera_info_.k[0], 0.0, camera_info_.k[2], 0.0,
      0.0, camera_info_.k[4], camera_info_.k[5], 0.0,
      0.0, 0.0, 1.0, 0.0};

    if (!has_intrinsics_) {
      RCLCPP_WARN(
        get_logger(),
        "未提供 camera_fx/camera_fy/camera_cx/camera_cy，使用估计内参 "
        "fx=%.1f fy=%.1f cx=%.1f cy=%.1f",
        camera_info_.k[0], camera_info_.k[4], camera_info_.k[2], camera_info_.k[5]);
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
    if (thread_.joinable()) {
      thread_.join();
    }
    capture_.stop();
    capture_.close();
  }

private:
  /// 解析本次要用的设备节点：参数留空时自动扫描。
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

  bool openCamera()
  {
    std::string device;
    if (!resolveDevice(device)) return false;

    // 格式留空 = 交给驱动决定；指定了则按名字解析。
    uint32_t fourcc = 0;
    if (!pixel_format_.empty()) {
      fourcc = robot_camera::V4L2Capture::parseFormat(pixel_format_);
      if (fourcc == 0) {
        RCLCPP_ERROR(
          get_logger(),
          "未知像素格式 '%s' (支持 YUYV/UYVY/MJPG/RGB24/BGR24/GREY/NV12/NV21/NV16/NV61/I420/YV12)",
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
    if (!error.empty()) {
      RCLCPP_WARN(get_logger(), "%s", error.c_str());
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

    RCLCPP_INFO(
      get_logger(), "相机就绪: %s %ux%u %s @%.0ffps -> %s",
      capture_.device().c_str(), capture_.width(), capture_.height(),
      robot_camera::V4L2Capture::formatName(capture_.pixelFormat()).c_str(),
      framerate_, image_topic_.c_str());
    return true;
  }

  void captureLoop()
  {
    while (running_ && rclcpp::ok()) {
      if (!capture_.isStreaming()) {
        if (!retryOpen()) {
          continue;
        }
      }

      robot_camera::Frame frame;
      std::string error;
      if (!capture_.readFrame(frame, kReadTimeoutMs, error)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "取帧失败: %s", error.c_str());
        if (++consecutive_errors_ >= kMaxConsecutiveErrors) {
          RCLCPP_ERROR(
            get_logger(), "连续 %d 次取帧失败，重新打开相机", consecutive_errors_);
          consecutive_errors_ = 0;
          capture_.stop();
          capture_.close();
        }
        continue;
      }
      consecutive_errors_ = 0;

      uint32_t out_w = capture_.width();
      uint32_t out_h = capture_.height();
      if (!robot_camera::convertToRgb8(
          capture_.pixelFormat(), frame.data, frame.size, capture_.width(),
          capture_.height(), capture_.bytesPerLine(), rgb_buf_, out_w, out_h, error))
      {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000, "格式转换失败: %s", error.c_str());
        capture_.requeue(frame, error);
        continue;
      }

      publish(out_w, out_h);
      capture_.requeue(frame, error);
    }
  }

  void publish(uint32_t w, uint32_t h)
  {
    const auto stamp = now();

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
      camera_info_.header.stamp = stamp;
      camera_info_.width = w;
      camera_info_.height = h;
      info_pub_->publish(camera_info_);
    }
  }

  /// 距上次尝试不足 error_retry_delay_ 时返回 false，避免忙等刷屏。
  bool retryOpen()
  {
    const auto now_tp = std::chrono::steady_clock::now();
    const auto elapsed = std::chrono::duration<double>(now_tp - last_open_attempt_);
    if (elapsed.count() < error_retry_delay_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      return false;
    }
    last_open_attempt_ = now_tp;
    RCLCPP_INFO(get_logger(), "尝试打开相机 ...");
    return openCamera();
  }

  robot_camera::V4L2Capture capture_;
  std::vector<uint8_t> rgb_buf_;

  std::string video_device_;
  std::string pixel_format_;
  std::string image_topic_;
  std::string info_topic_;
  std::string frame_id_;
  int width_ = 640;
  int height_ = 480;
  double framerate_ = 30.0;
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
  auto node = std::make_shared<CameraNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
