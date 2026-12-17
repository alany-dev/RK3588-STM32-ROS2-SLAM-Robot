// IMX415 cam0 (rkisp_mainpath) -> V4L2 multi-planar DMABUF capture (dma-heap)
// -> RGA hardware NV12->RGB888 conversion -> ROS 2 Image/CameraInfo.
// Frame timestamps use the kernel V4L2 buffer timestamp (CLOCK_MONOTONIC,
// start-of-frame/exposure) translated to ROS system time with a measured
// realtime-monotonic offset. IMU samples from /imu are linearly interpolated
// at the frame timestamp and republished on /camera/imu_sync.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <camera_info_manager/camera_info_manager.hpp>

#include <linux/videodev2.h>
#include <linux/dma-heap.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cerrno>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "im2d.h"

namespace {
double mono_now() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}
double real_now() {
  timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}
double stamp_sec(const builtin_interfaces::msg::Time & s) {
  return s.sec + s.nanosec * 1e-9;
}
builtin_interfaces::msg::Time to_stamp(double t) {
  builtin_interfaces::msg::Time s;
  s.sec = static_cast<int32_t>(std::floor(t));
  s.nanosec = static_cast<uint32_t>((t - std::floor(t)) * 1e9);
  return s;
}
}  // namespace

class CameraNode : public rclcpp::Node {
 public:
  CameraNode() : rclcpp::Node("camera") {
    video_device_ = declare_parameter<std::string>("video_device", "/dev/video11");
    width_ = declare_parameter<int>("width", 1280);
    height_ = declare_parameter<int>("height", 720);
    max_fps_ = declare_parameter<int>("max_fps", 30);
    num_buffers_ = declare_parameter<int>("num_buffers", 4);
    frame_id_ = declare_parameter<std::string>("frame_id", "mix415_optical_frame");
    image_topic_ = declare_parameter<std::string>("image_topic", "image_raw");
    info_topic_ = declare_parameter<std::string>("camera_info_topic", "camera_info");
    camera_name_ = declare_parameter<std::string>("camera_name", "imx415_cam0");
    camera_info_url_ = declare_parameter<std::string>("camera_info_url", "");
    dma_heap_ = declare_parameter<std::string>("dma_heap", "/dev/dma_heap/cma");
    output_heap_ = declare_parameter<std::string>("output_heap", "/dev/dma_heap/system-uncached");
    sync_enabled_ = declare_parameter<bool>("sync_enabled", true);
    sync_time_offset_sec_ = declare_parameter<double>("sync_time_offset_sec", 0.0);
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu");
    sync_topic_ = declare_parameter<std::string>("sync_topic", "/camera/imu_sync");
    const std::string color_space = declare_parameter<std::string>("color_space", "bt601_full");
    color_mode_ = IM_YUV_TO_RGB_BT601_FULL;
    if (color_space == "bt601_limit") color_mode_ = IM_YUV_TO_RGB_BT601_LIMIT;
    else if (color_space == "bt709_limit") color_mode_ = IM_YUV_TO_RGB_BT709_LIMIT;
    else if (color_space == "bt601_full") color_mode_ = IM_YUV_TO_RGB_BT601_FULL;

    image_pub_ = create_publisher<sensor_msgs::msg::Image>(image_topic_, rclcpp::QoS(5));
    info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(info_topic_, rclcpp::QoS(5));
    if (sync_enabled_) {
      sync_pub_ = create_publisher<sensor_msgs::msg::Imu>(sync_topic_, rclcpp::QoS(10));
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, rclcpp::QoS(50),
        [this](const sensor_msgs::msg::Imu::SharedPtr m) { on_imu(m); });
    }

    info_mgr_ = std::make_unique<camera_info_manager::CameraInfoManager>(
      this, camera_name_, camera_info_url_);
    default_info_.width = width_;
    default_info_.height = height_;
    default_info_.distortion_model = "plumb_bob";
    default_info_.d = {0.0, 0.0, 0.0, 0.0, 0.0};
    const double fx = declare_parameter<double>("fx", 0.0) > 0.0
      ? get_parameter("fx").as_double() : static_cast<double>(width_);
    const double fy = declare_parameter<double>("fy", 0.0) > 0.0
      ? get_parameter("fy").as_double() : static_cast<double>(width_);
    const double cx = declare_parameter<double>("cx", 0.0) > 0.0
      ? get_parameter("cx").as_double() : width_ / 2.0;
    const double cy = declare_parameter<double>("cy", 0.0) > 0.0
      ? get_parameter("cy").as_double() : height_ / 2.0;
    default_info_.k = {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0};
    default_info_.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    default_info_.p = {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0};

    update_clock_offset();
    open_camera();
    running_ = true;
    capture_thread_ = std::thread([this]() { capture_loop(); });
    RCLCPP_INFO(get_logger(),
      "camera started: %s %dx%d NV12->RGB8 (RGA), max_fps=%d, frame_id=%s, calibrated=%s, sync=%s",
      video_device_.c_str(), width_, height_, max_fps_, frame_id_.c_str(),
      info_mgr_->isCalibrated() ? "true" : "false", sync_enabled_ ? "true" : "false");
  }

  ~CameraNode() override {
    running_ = false;
    if (capture_thread_.joinable()) capture_thread_.join();
    if (v4l2_fd_ >= 0) {
      int type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
      ioctl(v4l2_fd_, VIDIOC_STREAMOFF, &type);
      v4l2_requestbuffers req{};
      req.count = 0;
      req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
      req.memory = V4L2_MEMORY_DMABUF;
      ioctl(v4l2_fd_, VIDIOC_REQBUFS, &req);
    }
    if (rgb_map_ && rgb_map_ != MAP_FAILED) munmap(rgb_map_, rgb_size_);
    if (rgb_fd_ >= 0) close(rgb_fd_);
    for (int fd : dmabuf_fds_) if (fd >= 0) close(fd);
    if (v4l2_fd_ >= 0) close(v4l2_fd_);
  }

 private:
  void update_clock_offset() {
    std::vector<double> offs;
    for (int i = 0; i < 31; ++i) {
      const double m = mono_now();
      const double r = real_now();
      offs.push_back(r - m);
    }
    std::sort(offs.begin(), offs.end());
    clock_offset_ = offs[offs.size() / 2];
  }

  int alloc_dmabuf(size_t len, const std::string & heap_path) {
    int heap = open(heap_path.c_str(), O_RDWR);
    if (heap < 0) {
      RCLCPP_ERROR(get_logger(), "cannot open dma-heap %s: %s", heap_path.c_str(), strerror(errno));
      return -1;
    }
    dma_heap_allocation_data data{};
    data.len = len;
    data.fd_flags = O_RDWR | O_CLOEXEC;
    data.heap_flags = 0;
    if (ioctl(heap, DMA_HEAP_IOCTL_ALLOC, &data) < 0) {
      RCLCPP_ERROR(get_logger(), "DMA_HEAP_IOCTL_ALLOC(%zu) failed: %s", len, strerror(errno));
      close(heap);
      return -1;
    }
    close(heap);
    return static_cast<int>(data.fd);
  }

  void open_camera() {
    v4l2_fd_ = open(video_device_.c_str(), O_RDWR | O_NONBLOCK);
    if (v4l2_fd_ < 0) throw std::runtime_error("open " + video_device_ + ": " + strerror(errno));
    v4l2_capability cap{};
    if (ioctl(v4l2_fd_, VIDIOC_QUERYCAP, &cap) < 0) throw std::runtime_error("VIDIOC_QUERYCAP failed");
    if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE_MPLANE) ||
        !(cap.capabilities & V4L2_CAP_STREAMING)) {
      throw std::runtime_error("device is not a multi-planar streaming capture device");
    }
    v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width = width_;
    fmt.fmt.pix_mp.height = height_;
    fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
    fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    fmt.fmt.pix_mp.num_planes = 1;
    if (ioctl(v4l2_fd_, VIDIOC_S_FMT, &fmt) < 0)
      throw std::runtime_error(std::string("VIDIOC_S_FMT NV12 failed: ") + strerror(errno));
    if (ioctl(v4l2_fd_, VIDIOC_G_FMT, &fmt) < 0)
      throw std::runtime_error("VIDIOC_G_FMT failed");
    width_ = fmt.fmt.pix_mp.width;
    height_ = fmt.fmt.pix_mp.height;
    stride_ = fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    if (stride_ == 0) stride_ = width_;
    sizeimage_ = fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
    if (sizeimage_ == 0) sizeimage_ = static_cast<size_t>(stride_) * height_ * 3 / 2;

    for (int i = 0; i < num_buffers_; ++i) {
      int fd = alloc_dmabuf(sizeimage_, dma_heap_);
      if (fd < 0) throw std::runtime_error("dma-heap allocation failed");
      dmabuf_fds_.push_back(fd);
    }
    v4l2_requestbuffers req{};
    req.count = static_cast<uint32_t>(num_buffers_);
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_DMABUF;
    if (ioctl(v4l2_fd_, VIDIOC_REQBUFS, &req) < 0)
      throw std::runtime_error(std::string("VIDIOC_REQBUFS DMABUF failed: ") + strerror(errno));
    num_buffers_ = static_cast<int>(req.count);
    for (int i = 0; i < num_buffers_; ++i) {
      if (!queue_buffer(i))
        throw std::runtime_error(std::string("VIDIOC_QBUF failed: ") + strerror(errno));
    }
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (ioctl(v4l2_fd_, VIDIOC_STREAMON, &type) < 0)
      throw std::runtime_error(std::string("VIDIOC_STREAMON failed: ") + strerror(errno));

    rgb_size_ = static_cast<size_t>(width_) * height_ * 3;
    rgb_fd_ = alloc_dmabuf(rgb_size_, output_heap_);
    if (rgb_fd_ < 0) throw std::runtime_error("rgb dma-heap allocation failed");
    rgb_map_ = static_cast<uint8_t *>(mmap(nullptr, rgb_size_, PROT_READ | PROT_WRITE,
                                           MAP_SHARED, rgb_fd_, 0));
    if (rgb_map_ == MAP_FAILED) throw std::runtime_error("mmap rgb buffer failed");
    RCLCPP_INFO(get_logger(), "V4L2 DMABUF capture: %dx%d stride=%d size=%zu bufs=%d",
                width_, height_, stride_, sizeimage_, num_buffers_);
  }

  bool queue_buffer(int index) {
    v4l2_buffer b{};
    v4l2_plane planes[1]{};
    b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    b.memory = V4L2_MEMORY_DMABUF;
    b.index = static_cast<uint32_t>(index);
    b.m.planes = planes;
    b.length = 1;
    planes[0].m.fd = dmabuf_fds_[index];
    planes[0].length = static_cast<uint32_t>(sizeimage_);
    return ioctl(v4l2_fd_, VIDIOC_QBUF, &b) == 0;
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr m) {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    imu_buf_.push_back(*m);
    const double now = real_now();
    while (!imu_buf_.empty() && stamp_sec(imu_buf_.front().header.stamp) < now - 1.0)
      imu_buf_.pop_front();
  }

  void publish_synced_imu(const builtin_interfaces::msg::Time & stamp, double t) {
    if (!sync_pub_) return;
    std::lock_guard<std::mutex> lock(imu_mutex_);
    if (imu_buf_.size() < 2) { sync_misses_++; return; }
    const double t_lookup = t + sync_time_offset_sec_;
    auto it = std::lower_bound(imu_buf_.begin(), imu_buf_.end(), t_lookup,
      [](const sensor_msgs::msg::Imu & m, double v) { return stamp_sec(m.header.stamp) < v; });
    if (it == imu_buf_.begin() || it == imu_buf_.end()) { sync_misses_++; return; }
    const auto & b = *it;
    const auto & a = *(it - 1);
    const double ta = stamp_sec(a.header.stamp);
    const double tb = stamp_sec(b.header.stamp);
    const double alpha = (tb > ta) ? (t_lookup - ta) / (tb - ta) : 0.0;
    if (alpha < -0.001 || alpha > 1.001 || (tb - ta) > 0.05) { sync_misses_++; return; }
    sensor_msgs::msg::Imu out;
    out.header.stamp = stamp;
    out.header.frame_id = a.header.frame_id;
    out.orientation_covariance[0] = -1.0;
    out.angular_velocity.x = a.angular_velocity.x + alpha * (b.angular_velocity.x - a.angular_velocity.x);
    out.angular_velocity.y = a.angular_velocity.y + alpha * (b.angular_velocity.y - a.angular_velocity.y);
    out.angular_velocity.z = a.angular_velocity.z + alpha * (b.angular_velocity.z - a.angular_velocity.z);
    out.linear_acceleration.x = a.linear_acceleration.x + alpha * (b.linear_acceleration.x - a.linear_acceleration.x);
    out.linear_acceleration.y = a.linear_acceleration.y + alpha * (b.linear_acceleration.y - a.linear_acceleration.y);
    out.linear_acceleration.z = a.linear_acceleration.z + alpha * (b.linear_acceleration.z - a.linear_acceleration.z);
    out.angular_velocity_covariance = a.angular_velocity_covariance;
    out.linear_acceleration_covariance = a.linear_acceleration_covariance;
    sync_pub_->publish(out);
  }

  void capture_loop() {
    double last_pub = -1.0;
    double last_stat = mono_now();
    uint64_t captured = 0, published = 0;
    const double min_period = max_fps_ > 0 ? 1.0 / max_fps_ : 0.0;
    while (running_) {
      fd_set fds;
      FD_ZERO(&fds);
      FD_SET(v4l2_fd_, &fds);
      timeval tv{0, 200000};
      int r = select(v4l2_fd_ + 1, &fds, nullptr, nullptr, &tv);
      if (r <= 0) continue;
      v4l2_buffer b{};
      v4l2_plane planes[1]{};
      b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
      b.memory = V4L2_MEMORY_DMABUF;
      b.m.planes = planes;
      b.length = 1;
      if (ioctl(v4l2_fd_, VIDIOC_DQBUF, &b) < 0) {
        if (errno == EAGAIN) continue;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "VIDIOC_DQBUF: %s", strerror(errno));
        continue;
      }
      captured++;
      const double ts_mono = b.timestamp.tv_sec + b.timestamp.tv_usec * 1e-6;
      if (min_period > 0.0 && last_pub >= 0.0 && (ts_mono - last_pub) < min_period - 0.002) {
        queue_buffer(static_cast<int>(b.index));
        continue;
      }
      if ((captured & 0xff) == 0) update_clock_offset();
      const double ts_real = ts_mono + clock_offset_;

      rga_buffer_t src = wrapbuffer_fd(dmabuf_fds_[b.index], width_, height_,
                                       RK_FORMAT_YCbCr_420_SP, stride_, height_);
      // RGA wstride is in pixels for RGB888, not bytes.
      rga_buffer_t dst = wrapbuffer_fd(rgb_fd_, width_, height_, RK_FORMAT_RGB_888,
                                       width_, height_);
      IM_STATUS st = imcvtcolor(src, dst, RK_FORMAT_YCbCr_420_SP, RK_FORMAT_RGB_888, color_mode_);
      if (st != IM_STATUS_SUCCESS) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "RGA convert failed: %d", (int)st);
        queue_buffer(static_cast<int>(b.index));
        continue;
      }

      const auto stamp = to_stamp(ts_real);
      sensor_msgs::msg::Image img;
      img.header.stamp = stamp;
      img.header.frame_id = frame_id_;
      img.height = static_cast<uint32_t>(height_);
      img.width = static_cast<uint32_t>(width_);
      img.encoding = "rgb8";
      img.is_bigendian = 0;
      img.step = static_cast<uint32_t>(width_ * 3);
      img.data.resize(rgb_size_);
      std::memcpy(img.data.data(), rgb_map_, rgb_size_);
      image_pub_->publish(img);

      sensor_msgs::msg::CameraInfo info;
      if (info_mgr_->isCalibrated()) {
        info = info_mgr_->getCameraInfo();
        info.width = static_cast<uint32_t>(width_);
        info.height = static_cast<uint32_t>(height_);
      } else {
        info = default_info_;
      }
      info.header = img.header;
      info_pub_->publish(info);

      publish_synced_imu(stamp, ts_real);
      last_pub = ts_mono;
      published++;
      queue_buffer(static_cast<int>(b.index));

      const double now = mono_now();
      if (now - last_stat >= 5.0) {
        RCLCPP_INFO(get_logger(),
          "capture %llu published %llu (%.1f fps), sync_misses %llu, clock_offset %.6f s",
          (unsigned long long)captured, (unsigned long long)published,
          published / (now - last_stat), (unsigned long long)sync_misses_, clock_offset_);
        last_stat = now;
        captured = 0;
        published = 0;
      }
    }
  }

  std::string video_device_, frame_id_, image_topic_, info_topic_, camera_name_, camera_info_url_;
  std::string dma_heap_, output_heap_, imu_topic_, sync_topic_;
  int width_, height_, max_fps_, num_buffers_;
  int stride_{0};
  size_t sizeimage_{0}, rgb_size_{0};
  int color_mode_{IM_YUV_TO_RGB_BT601_FULL};
  bool sync_enabled_{true};
  double sync_time_offset_sec_{0.0};
  int v4l2_fd_{-1}, rgb_fd_{-1};
  uint8_t * rgb_map_{nullptr};
  std::vector<int> dmabuf_fds_;
  std::atomic<bool> running_{false};
  std::thread capture_thread_;
  double clock_offset_{0.0};
  std::atomic<uint64_t> sync_misses_{0};
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr sync_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  std::unique_ptr<camera_info_manager::CameraInfoManager> info_mgr_;
  sensor_msgs::msg::CameraInfo default_info_;
  std::mutex imu_mutex_;
  std::deque<sensor_msgs::msg::Imu> imu_buf_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<CameraNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("camera"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
