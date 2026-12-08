// v4l2_capture.hpp — 通用 V4L2 采集封装 (mmap 流式 IO)
//
// 只依赖 Linux V4L2 API (<linux/videodev2.h>)，不依赖任何 ROS 包，
// 便于单独测试与复用。
#ifndef ROBOT_CAMERA__V4L2_CAPTURE_HPP_
#define ROBOT_CAMERA__V4L2_CAPTURE_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robot_camera
{

/// 一帧图像的非拥有视图；释放时把 index 交回 requeue。
struct Frame
{
  const uint8_t * data = nullptr;
  size_t size = 0;
  uint32_t index = 0;
  uint32_t sequence = 0;
  // CLOCK_MONOTONIC 纳秒时间戳；timestamp_valid=false 时调用方必须回退到当前时钟。
  uint64_t timestamp_ns = 0;
  bool timestamp_valid = false;
};

/// V4L2 mmap 采集设备。
///
/// 生命周期：open() -> start() -> [readFrame() -> ... -> requeue()] -> stop() -> close()
/// 所有方法返回 false 时通过 error 输出可读原因。
class V4L2Capture
{
public:
  V4L2Capture() = default;
  ~V4L2Capture();

  V4L2Capture(const V4L2Capture &) = delete;
  V4L2Capture & operator=(const V4L2Capture &) = delete;

  /// 打开设备并协商格式。pixel_format 为 FOURCC（如 V4L2_PIX_FMT_YUYV）。
  /// pixel_format 传 0 表示让驱动给默认格式（适合格式不确定的 MIPI 相机）。
  /// framerate <= 0 时不下发帧率。
  bool open(
    const std::string & device, uint32_t width, uint32_t height,
    uint32_t pixel_format, double framerate, std::string & error);

  /// 申请缓冲区并开始流式传输。
  bool start(std::string & error);

  /// 停止流式传输并释放缓冲区（可重复调用）。
  void stop();

  /// 关闭设备（可重复调用）。
  void close();

  bool isStreaming() const { return streaming_; }

  /// 取一帧。timeout_ms < 0 表示永久阻塞。成功后必须调用 requeue()。
  bool readFrame(Frame & frame, int timeout_ms, std::string & error);

  /// 把缓冲区交还驱动。
  bool requeue(const Frame & frame, std::string & error);

  uint32_t width() const { return width_; }
  uint32_t height() const { return height_; }
  uint32_t pixelFormat() const { return pixel_format_; }
  uint32_t bytesPerLine() const { return bytes_per_line_; }
  size_t bufferSize() const { return buffer_size_; }
  const std::string & device() const { return device_; }

  /// "YUYV" / "MJPG" / "NV12" 之类的名字 -> FOURCC；无法识别返回 0。
  static uint32_t parseFormat(const std::string & name);

  /// FOURCC -> 4 字符可读名。
  static std::string formatName(uint32_t fourcc);

  /// 设备支持的所有采集格式名（用于错误提示）。
  static std::string supportedFormats(const std::string & device);

  /// 扫描 /dev/video0..63，返回支持采集+流式的设备节点（USB UVC 与 MIPI CSI 都在内）。
  static std::vector<std::string> listCaptureDevices();

private:
  bool xioctl(unsigned long request, void * arg, std::string & error);
  void unmapBuffers();

  int fd_ = -1;
  bool streaming_ = false;
  std::string device_;
  uint32_t width_ = 0;
  uint32_t height_ = 0;
  uint32_t pixel_format_ = 0;
  uint32_t bytes_per_line_ = 0;
  size_t buffer_size_ = 0;
  std::vector<void *> buffers_;
  std::vector<size_t> buffer_lengths_;
};

}  // namespace robot_camera

#endif  // ROBOT_CAMERA__V4L2_CAPTURE_HPP_
