// v4l2_capture.cpp — V4L2 mmap 采集实现
#include "robot_camera/v4l2_capture.hpp"

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <cctype>
#include <cstring>
#include <limits>
#include <sstream>

namespace robot_camera
{

namespace
{

constexpr uint32_t kBufferCount = 4;

/// ioctl 被信号打断时重试，其余错误转成可读文案。
int retryIoctl(int fd, unsigned long request, void * arg)
{
  int ret;
  do {
    ret = ioctl(fd, request, arg);
  } while (ret == -1 && errno == EINTR);
  return ret;
}

std::string errnoText(const char * what)
{
  std::ostringstream oss;
  oss << what << ": " << std::strerror(errno) << " (errno=" << errno << ")";
  return oss.str();
}

}  // namespace

V4L2Capture::~V4L2Capture()
{
  stop();
  close();
}

bool V4L2Capture::xioctl(unsigned long request, void * arg, std::string & error)
{
  if (retryIoctl(fd_, request, arg) == -1) {
    error = errnoText("ioctl");
    return false;
  }
  return true;
}

uint32_t V4L2Capture::parseFormat(const std::string & name)
{
  std::string upper;
  upper.reserve(name.size());
  for (char c : name) {
    upper.push_back(static_cast<char>(::toupper(static_cast<unsigned char>(c))));
  }

  // UVC 常见
  if (upper == "YUYV" || upper == "YUY2") return V4L2_PIX_FMT_YUYV;
  if (upper == "UYVY") return V4L2_PIX_FMT_UYVY;
  if (upper == "MJPG" || upper == "MJPEG") return V4L2_PIX_FMT_MJPEG;
  if (upper == "JPEG") return V4L2_PIX_FMT_JPEG;
  if (upper == "RGB24" || upper == "RGB3") return V4L2_PIX_FMT_RGB24;
  if (upper == "BGR24" || upper == "BGR3") return V4L2_PIX_FMT_BGR24;
  if (upper == "GREY" || upper == "GRAY") return V4L2_PIX_FMT_GREY;

  // MIPI / CSI-2 常见
  if (upper == "NV12") return V4L2_PIX_FMT_NV12;
  if (upper == "NV21") return V4L2_PIX_FMT_NV21;
  if (upper == "NV16") return V4L2_PIX_FMT_NV16;
  if (upper == "NV61") return V4L2_PIX_FMT_NV61;
  if (upper == "I420" || upper == "YUV420") return V4L2_PIX_FMT_YUV420;
  if (upper == "YV12" || upper == "YVU420") return V4L2_PIX_FMT_YVU420;

  return 0;
}

/// 列出 /dev/video* 中所有能采集的设备，用于 device 留空时自动挑选。
std::vector<std::string> V4L2Capture::listCaptureDevices()
{
  std::vector<std::string> result;
  for (int i = 0; i < 64; ++i) {
    const std::string dev = "/dev/video" + std::to_string(i);
    int fd = ::open(dev.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) continue;

    v4l2_capability cap{};
    const bool ok = retryIoctl(fd, VIDIOC_QUERYCAP, &cap) == 0 &&
      (cap.capabilities & V4L2_CAP_VIDEO_CAPTURE) &&
      (cap.capabilities & V4L2_CAP_STREAMING);
    ::close(fd);
    if (ok) result.push_back(dev);
  }
  return result;
}

std::string V4L2Capture::formatName(uint32_t fourcc)
{
  std::string name(4, ' ');
  name[0] = static_cast<char>(fourcc & 0xff);
  name[1] = static_cast<char>((fourcc >> 8) & 0xff);
  name[2] = static_cast<char>((fourcc >> 16) & 0xff);
  name[3] = static_cast<char>((fourcc >> 24) & 0xff);
  return name;
}

std::string V4L2Capture::supportedFormats(const std::string & device)
{
  int fd = ::open(device.c_str(), O_RDWR | O_NONBLOCK);
  if (fd < 0) return "<无法打开设备>";

  std::ostringstream oss;
  bool first = true;
  for (uint32_t i = 0; i < 32; ++i) {
    v4l2_fmtdesc desc{};
    desc.index = i;
    desc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (retryIoctl(fd, VIDIOC_ENUM_FMT, &desc) == -1) break;
    if (!first) oss << ", ";
    oss << formatName(desc.pixelformat);
    first = false;
  }
  ::close(fd);
  return first ? "<无可用采集格式>" : oss.str();
}

bool V4L2Capture::open(
  const std::string & device, uint32_t width, uint32_t height,
  uint32_t pixel_format, double framerate, std::string & error)
{
  close();

  fd_ = ::open(device.c_str(), O_RDWR | O_NONBLOCK);
  if (fd_ < 0) {
    error = errnoText(("无法打开 " + device).c_str());
    return false;
  }

  v4l2_capability cap{};
  if (!xioctl(VIDIOC_QUERYCAP, &cap, error)) {
    error = device + " 不是 V4L2 设备: " + error;
    close();
    return false;
  }
  if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE)) {
    error = device + " 不支持 V4L2_CAP_VIDEO_CAPTURE";
    close();
    return false;
  }
  if (!(cap.capabilities & V4L2_CAP_STREAMING)) {
    error = device + " 不支持流式 IO (V4L2_CAP_STREAMING)";
    close();
    return false;
  }

  // 协商格式：内核会就近调整，返回前把实际值写回成员。
  // pixel_format == 0 表示不指定格式，交给驱动决定（MIPI 相机常用）。
  v4l2_format fmt{};
  fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  fmt.fmt.pix.width = width;
  fmt.fmt.pix.height = height;
  fmt.fmt.pix.pixelformat = pixel_format;
  fmt.fmt.pix.field = V4L2_FIELD_NONE;
  if (!xioctl(VIDIOC_S_FMT, &fmt, error)) {
    error = device + " 设置格式失败 (" + formatName(pixel_format) + "): " + error;
    close();
    return false;
  }
  if (pixel_format != 0 && fmt.fmt.pix.pixelformat != pixel_format) {
    error = device + " 不接受 " + formatName(pixel_format) + "，可用格式: " +
      supportedFormats(device);
    close();
    return false;
  }

  width_ = fmt.fmt.pix.width;
  height_ = fmt.fmt.pix.height;
  pixel_format_ = fmt.fmt.pix.pixelformat;
  bytes_per_line_ = fmt.fmt.pix.bytesperline;
  buffer_size_ = fmt.fmt.pix.sizeimage;
  device_ = device;

  if (width_ != width || height_ != height) {
    error = "分辨率被驱动调整为 " + std::to_string(width_) + "x" +
      std::to_string(height_) + " (请求 " + std::to_string(width) + "x" +
      std::to_string(height) + ")";
    // 非致命：调用方按 width()/height() 使用即可，这里只是提示。
  }

  if (framerate > 0.0) {
    v4l2_streamparm parm{};
    parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (retryIoctl(fd_, VIDIOC_G_PARM, &parm) == 0 &&
      (parm.parm.capture.capability & V4L2_CAP_TIMEPERFRAME))
    {
      parm.parm.capture.timeperframe.numerator = 1;
      parm.parm.capture.timeperframe.denominator =
        static_cast<uint32_t>(framerate + 0.5);
      retryIoctl(fd_, VIDIOC_S_PARM, &parm);
    }
  }

  error.clear();
  return true;
}

bool V4L2Capture::start(std::string & error)
{
  if (fd_ < 0) {
    error = "设备未打开";
    return false;
  }
  if (streaming_) {
    error.clear();
    return true;
  }

  v4l2_requestbuffers req{};
  req.count = kBufferCount;
  req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;
  if (!xioctl(VIDIOC_REQBUFS, &req, error)) {
    error = "VIDIOC_REQBUFS 失败: " + error;
    return false;
  }
  if (req.count < 2) {
    error = "驱动分配的缓冲区不足 (count=" + std::to_string(req.count) + ")";
    return false;
  }

  buffers_.assign(req.count, nullptr);
  buffer_lengths_.assign(req.count, 0);
  for (uint32_t i = 0; i < req.count; ++i) {
    v4l2_buffer buf{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (!xioctl(VIDIOC_QUERYBUF, &buf, error)) {
      error = "VIDIOC_QUERYBUF 失败: " + error;
      unmapBuffers();
      return false;
    }
    void * p = mmap(
      nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_,
      static_cast<off_t>(buf.m.offset));
    if (p == MAP_FAILED) {
      error = errnoText("mmap");
      unmapBuffers();
      return false;
    }
    buffers_[i] = p;
    // 每个 buffer 的实际长度可能不同 (尤其 MJPG 变长帧)，单独记录以便 munmap 正确解映射。
    buffer_lengths_[i] = buf.length;
    if (buf.length > buffer_size_) buffer_size_ = buf.length;

    if (!xioctl(VIDIOC_QBUF, &buf, error)) {
      error = "VIDIOC_QBUF 失败: " + error;
      unmapBuffers();
      return false;
    }
  }

  v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (!xioctl(VIDIOC_STREAMON, &type, error)) {
    error = "VIDIOC_STREAMON 失败: " + error;
    unmapBuffers();
    return false;
  }
  streaming_ = true;
  error.clear();
  return true;
}

void V4L2Capture::stop()
{
  if (fd_ >= 0 && streaming_) {
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    retryIoctl(fd_, VIDIOC_STREAMOFF, &type);
  }
  streaming_ = false;
  unmapBuffers();
}

void V4L2Capture::close()
{
  stop();
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  device_.clear();
  width_ = height_ = pixel_format_ = bytes_per_line_ = 0;
  buffer_size_ = 0;
  buffer_lengths_.clear();
}

void V4L2Capture::unmapBuffers()
{
  // 必须用 mmap 时各自的长度 munmap，统一用 buffer_size_ 会解错后面的映射。
  for (size_t i = 0; i < buffers_.size(); ++i) {
    void * p = buffers_[i];
    if (p != nullptr && p != MAP_FAILED) {
      munmap(p, i < buffer_lengths_.size() ? buffer_lengths_[i] : buffer_size_);
    }
  }
  buffers_.clear();
  buffer_lengths_.clear();
}

bool V4L2Capture::readFrame(Frame & frame, int timeout_ms, std::string & error)
{
  if (!streaming_) {
    error = "未开始流式传输";
    return false;
  }

  pollfd pfd{};
  pfd.fd = fd_;
  pfd.events = POLLIN;
  int pr;
  do {
    pr = poll(&pfd, 1, timeout_ms);
  } while (pr == -1 && errno == EINTR);

  if (pr == 0) {
    error = "取帧超时 (" + std::to_string(timeout_ms) + " ms)";
    return false;
  }
  if (pr < 0) {
    error = errnoText("poll");
    return false;
  }
  if (pfd.revents & (POLLERR | POLLNVAL)) {
    error = "设备异常 (poll revents=" + std::to_string(pfd.revents) + ")";
    return false;
  }

  v4l2_buffer buf{};
  buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buf.memory = V4L2_MEMORY_MMAP;
  if (!xioctl(VIDIOC_DQBUF, &buf, error)) {
    if (errno == EAGAIN) {
      error = "EAGAIN: 暂无可取帧";
    } else {
      error = "VIDIOC_DQBUF 失败: " + error;
    }
    return false;
  }

  frame = Frame{};
  if (buf.index >= buffers_.size()) {
    error = "驱动返回非法缓冲区索引 " + std::to_string(buf.index);
    return false;
  }
  if (buf.bytesused > buffer_lengths_[buf.index]) {
    error = "DQBUF bytesused=" + std::to_string(buf.bytesused) + " 超过映射长度 " +
      std::to_string(buffer_lengths_[buf.index]);
    // 即使内容不可信，也必须归还已经出队的合法缓冲区，避免耗尽队列。
    v4l2_buffer rejected = buf;
    if (retryIoctl(fd_, VIDIOC_QBUF, &rejected) == -1) {
      error += "; 归还非法帧缓冲区失败: " + errnoText("VIDIOC_QBUF");
    }
    return false;
  }

  frame.data = static_cast<const uint8_t *>(buffers_[buf.index]);
  frame.size = buf.bytesused;
  frame.index = buf.index;
  frame.sequence = buf.sequence;
  const auto timestamp_kind = buf.flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK;
  const bool valid_clock = !(buf.flags & V4L2_BUF_FLAG_TIMESTAMP_UNKNOWN) &&
    (timestamp_kind == V4L2_BUF_FLAG_TSTAMP_SRC_SOE ||
    timestamp_kind == V4L2_BUF_FLAG_TSTAMP_SRC_EOF) &&
    ((buf.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC ||
    (buf.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_COPY);
  const bool valid_fields = buf.timestamp.tv_sec >= 0 && buf.timestamp.tv_usec >= 0 &&
    buf.timestamp.tv_usec < 1000000 &&
    static_cast<uint64_t>(buf.timestamp.tv_sec) <=
    (static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) / 1000000000ULL);
  if (valid_clock && valid_fields) {
    frame.timestamp_ns = static_cast<uint64_t>(buf.timestamp.tv_sec) * 1000000000ULL +
      static_cast<uint64_t>(buf.timestamp.tv_usec) * 1000ULL;
    frame.timestamp_valid = frame.timestamp_ns != 0;
  }
  error.clear();
  return true;
}

bool V4L2Capture::requeue(const Frame & frame, std::string & error)
{
  if (fd_ < 0 || !streaming_) {
    error = "未开始流式传输";
    return false;
  }
  v4l2_buffer buf{};
  buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buf.memory = V4L2_MEMORY_MMAP;
  buf.index = frame.index;
  if (!xioctl(VIDIOC_QBUF, &buf, error)) {
    error = "VIDIOC_QBUF 失败: " + error;
    return false;
  }
  error.clear();
  return true;
}

}  // namespace robot_camera
