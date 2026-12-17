// Camera-back MPU6050 via the Rockchip sensor framework (mpu6500_acc /
// mpu6500_gyro bound on I2C3 0x68). Enables /dev/mma8452_daemon and
// /dev/gyrosensor, reads evdev input devices "gsensor"/"gyro" and publishes
// sensor_msgs/Imu. Optional YAML calibration: gyro_bias_dps, accel_bias_mps2,
// accel_scale, axis_rotation (row-major 3x3, chip -> frame).
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <linux/input.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <dirent.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace {
constexpr unsigned long GSENSOR_IOCTL_CLOSE = 0x6102;
constexpr unsigned long GSENSOR_IOCTL_START = 0x6103;
constexpr unsigned long GSENSOR_IOCTL_APP_SET_RATE = 0x40026110;
constexpr unsigned long L3G4200D_IOCTL_SET_DELAY = 0x40044D00;
constexpr unsigned long L3G4200D_IOCTL_SET_ENABLE = 0x40044D02;

double real_now() { timespec ts; clock_gettime(CLOCK_REALTIME, &ts); return ts.tv_sec + ts.tv_nsec * 1e-9; }
double mono_now() { timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return ts.tv_sec + ts.tv_nsec * 1e-9; }

std::string find_event_device(const std::string & name) {
  DIR * dir = opendir("/sys/class/input");
  if (!dir) return "";
  std::vector<std::string> events;
  while (dirent * e = readdir(dir)) {
    std::string n = e->d_name;
    if (n.rfind("event", 0) == 0) events.push_back(n);
  }
  closedir(dir);
  std::sort(events.begin(), events.end());
  for (const auto & ev : events) {
    std::ifstream f("/sys/class/input/" + ev + "/device/name");
    std::string s;
    if (std::getline(f, s)) {
      while (!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ')) s.pop_back();
      if (s == name) return "/dev/input/" + ev;
    }
  }
  return "";
}
}  // namespace

class Mpu6050Node : public rclcpp::Node {
 public:
  Mpu6050Node() : rclcpp::Node("mpu6050") {
    accel_misc_ = declare_parameter<std::string>("accel_misc", "/dev/mma8452_daemon");
    gyro_misc_ = declare_parameter<std::string>("gyro_misc", "/dev/gyrosensor");
    accel_event_name_ = declare_parameter<std::string>("accel_event_name", "gsensor");
    gyro_event_name_ = declare_parameter<std::string>("gyro_event_name", "gyro");
    frame_id_ = declare_parameter<std::string>("frame_id", "camera_imu_link");
    gyro_lsb_ = declare_parameter<double>("gyro_lsb_per_dps", 131.0);
    accel_lsb_ = declare_parameter<double>("accel_lsb_per_g", 16384.0);
    poll_ms_ = declare_parameter<int>("poll_delay_ms", 4);
    calibrate_on_start_ = declare_parameter<bool>("calibrate_on_start", true);
    calibrate_samples_ = declare_parameter<int>("calibrate_samples", 100);
    calibration_file_ = declare_parameter<std::string>("calibration_file", "");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "imu");
    const auto rot = declare_parameter<std::vector<double>>(
      "axis_rotation", {1, 0, 0, 0, 1, 0, 0, 0, 1});
    for (int i = 0; i < 9 && i < (int)rot.size(); ++i) rotation_[i] = rot[i];
    scale_ = {1.0, 1.0, 1.0};
    bias_ = {0.0, 0.0, 0.0};
    load_calibration();

    accel_misc_fd_ = open(accel_misc_.c_str(), O_RDWR);
    gyro_misc_fd_ = open(gyro_misc_.c_str(), O_RDWR);
    if (accel_misc_fd_ < 0 || gyro_misc_fd_ < 0)
      throw std::runtime_error("cannot open sensor misc devices");
    ioctl(accel_misc_fd_, GSENSOR_IOCTL_START, 0);
    int enable = 1;
    ioctl(gyro_misc_fd_, L3G4200D_IOCTL_SET_ENABLE, &enable);
    if (poll_ms_ > 0) {
      short rate = static_cast<short>(poll_ms_ + 4);
      ioctl(accel_misc_fd_, GSENSOR_IOCTL_APP_SET_RATE, &rate);
      int r = poll_ms_ + 4;
      ioctl(gyro_misc_fd_, L3G4200D_IOCTL_SET_DELAY, &r);
    }
    accel_event_ = find_event_device(accel_event_name_);
    gyro_event_ = find_event_device(gyro_event_name_);
    if (accel_event_.empty() || gyro_event_.empty())
      throw std::runtime_error("evdev input devices not found: accel='" + accel_event_ +
                               "' gyro='" + gyro_event_ + "'");
    accel_fd_ = open(accel_event_.c_str(), O_RDONLY | O_NONBLOCK);
    gyro_fd_ = open(gyro_event_.c_str(), O_RDONLY | O_NONBLOCK);
    if (accel_fd_ < 0 || gyro_fd_ < 0) throw std::runtime_error("cannot open evdev devices");

    pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic_, rclcpp::QoS(50));
    clock_offset_ = real_now() - mono_now();
    timer_ = create_wall_timer(std::chrono::milliseconds(5), [this]() { poll(); });
    RCLCPP_INFO(get_logger(),
      "MPU6050 enabled: accel=%s gyro=%s poll_delay_ms=%d gyro_bias_source=%s frame=%s",
      accel_event_.c_str(), gyro_event_.c_str(), poll_ms_,
      has_bias_ ? "calibration_file" : (calibrate_on_start_ ? "startup" : "zero"),
      frame_id_.c_str());
  }

  ~Mpu6050Node() override {
    int disable = 0;
    if (gyro_misc_fd_ >= 0) ioctl(gyro_misc_fd_, L3G4200D_IOCTL_SET_ENABLE, &disable);
    if (accel_misc_fd_ >= 0) ioctl(accel_misc_fd_, GSENSOR_IOCTL_CLOSE, 0);
    for (int fd : {accel_fd_, gyro_fd_, accel_misc_fd_, gyro_misc_fd_}) if (fd >= 0) close(fd);
  }

 private:
  static std::vector<double> read_vec(const YAML::Node & n, const char * key, int len) {
    std::vector<double> out;
    if (n[key] && n[key].IsSequence()) {
      for (const auto & v : n[key]) out.push_back(v.as<double>());
    }
    if ((int)out.size() != len) return {};
    return out;
  }

  void load_calibration() {
    if (calibration_file_.empty()) return;
    try {
      YAML::Node cfg = YAML::LoadFile(calibration_file_);
      auto gb = read_vec(cfg, "gyro_bias_dps", 3);
      if (!gb.empty()) { for (int i = 0; i < 3; ++i) bias_[i] = gb[i]; has_bias_ = true; }
      auto ab = read_vec(cfg, "accel_bias_mps2", 3);
      if (!ab.empty()) for (int i = 0; i < 3; ++i) accel_bias_[i] = ab[i];
      auto sc = read_vec(cfg, "accel_scale", 3);
      if (!sc.empty()) for (int i = 0; i < 3; ++i) scale_[i] = sc[i];
      auto rot = read_vec(cfg, "axis_rotation", 9);
      if (!rot.empty()) for (int i = 0; i < 9; ++i) rotation_[i] = rot[i];
      RCLCPP_INFO(get_logger(), "loaded calibration %s", calibration_file_.c_str());
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "calibration file %s not loaded: %s",
                  calibration_file_.c_str(), e.what());
    }
  }

  void read_events(int fd, bool accel) {
    unsigned char buf[sizeof(input_event) * 64];
    for (;;) {
      ssize_t n = read(fd, buf, sizeof(buf));
      if (n <= 0) break;
      for (ssize_t off = 0; off + (ssize_t)sizeof(input_event) <= n; off += sizeof(input_event)) {
        input_event ev;
        std::memcpy(&ev, buf + off, sizeof(ev));
        if (ev.type == EV_SYN && ev.code == SYN_REPORT) {
          if (accel) {
            syn_time_ = ev.time.tv_sec + ev.time.tv_usec * 1e-6;
            if (accel_mask_ == 7) { accel_ready_ = true; new_accel_syn_ = true; }
          } else if (gyro_mask_ == 7) {
            gyro_ready_ = true;
          }
        } else if (accel && ev.type == EV_ABS && ev.code <= ABS_Z) {
          accel_raw_[ev.code] = ev.value;
          accel_mask_ |= 1 << ev.code;
        } else if (!accel && ev.type == EV_REL && ev.code >= ABS_RX && ev.code <= ABS_RZ) {
          gyro_raw_[ev.code - ABS_RX] = ev.value;
          gyro_mask_ |= 1 << (ev.code - ABS_RX);
        }
      }
    }
  }

  void poll() {
    read_events(accel_fd_, true);
    read_events(gyro_fd_, false);
    if (!accel_ready_ || !gyro_ready_ || !new_accel_syn_) return;
    new_accel_syn_ = false;
    double gyro_dps[3] = {
      gyro_raw_[0] / gyro_lsb_, gyro_raw_[1] / gyro_lsb_, gyro_raw_[2] / gyro_lsb_};
    if (calibrate_on_start_ && !calibrated_ && !has_bias_) {
      for (int i = 0; i < 3; ++i) cal_sum_[i] += gyro_dps[i];
      cal_n_++;
      if (cal_n_ >= calibrate_samples_) {
        for (int i = 0; i < 3; ++i) bias_[i] = cal_sum_[i] / cal_n_;
        calibrated_ = true;
        RCLCPP_INFO(get_logger(), "gyro bias (dps): %.4f %.4f %.4f", bias_[0], bias_[1], bias_[2]);
      }
      return;
    }
    calibrated_ = true;
    const double g = 9.80665;
    double gyro_rad[3], accel_ms2[3];
    for (int i = 0; i < 3; ++i) {
      gyro_rad[i] = (gyro_dps[i] - bias_[i]) * M_PI / 180.0;
      accel_ms2[i] = accel_raw_[i] / accel_lsb_ * g * scale_[i] - accel_bias_[i];
    }
    double gr[3] = {0, 0, 0}, ar[3] = {0, 0, 0};
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) {
        gr[r] += rotation_[r * 3 + c] * gyro_rad[c];
        ar[r] += rotation_[r * 3 + c] * accel_ms2[c];
      }
    double t = syn_time_ > 0 ? syn_time_ : real_now();
    if (t < 1e9) t += clock_offset_;
    sensor_msgs::msg::Imu msg;
    msg.header.stamp.sec = static_cast<int32_t>(std::floor(t));
    msg.header.stamp.nanosec = static_cast<uint32_t>((t - std::floor(t)) * 1e9);
    msg.header.frame_id = frame_id_;
    msg.orientation_covariance[0] = -1.0;
    msg.angular_velocity.x = gr[0]; msg.angular_velocity.y = gr[1]; msg.angular_velocity.z = gr[2];
    msg.linear_acceleration.x = ar[0]; msg.linear_acceleration.y = ar[1]; msg.linear_acceleration.z = ar[2];
    msg.angular_velocity_covariance = {0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01};
    msg.linear_acceleration_covariance = {0.05, 0, 0, 0, 0.05, 0, 0, 0, 0.05};
    pub_->publish(msg);
    if (++samples_ == 1) RCLCPP_INFO(get_logger(), "first Imu message published");
  }

  std::string accel_misc_, gyro_misc_, accel_event_name_, gyro_event_name_, frame_id_;
  std::string calibration_file_, imu_topic_, accel_event_, gyro_event_;
  double gyro_lsb_{131.0}, accel_lsb_{16384.0}, clock_offset_{0.0}, syn_time_{0.0};
  int poll_ms_{10}, calibrate_samples_{100};
  bool calibrate_on_start_{true}, calibrated_{false}, has_bias_{false};
  int accel_misc_fd_{-1}, gyro_misc_fd_{-1}, accel_fd_{-1}, gyro_fd_{-1};
  std::array<double, 3> bias_{{0, 0, 0}}, scale_{{1, 1, 1}}, accel_bias_{{0, 0, 0}}, cal_sum_{{0, 0, 0}};
  std::array<double, 9> rotation_{{1, 0, 0, 0, 1, 0, 0, 0, 1}};
  std::array<int, 3> accel_raw_{{0, 0, 0}}, gyro_raw_{{0, 0, 0}};
  bool accel_ready_{false}, gyro_ready_{false}, new_accel_syn_{false};
  int accel_mask_{0}, gyro_mask_{0};
  int cal_n_{0};
  uint64_t samples_{0};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<Mpu6050Node>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mpu6050"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
