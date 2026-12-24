// Copyright 2026 alany-dev
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#include "robot_webrtc/av/eis/imu_reader.hpp"

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <utility>

namespace robot_webrtc::av
{
namespace
{
constexpr double kGyroLsbPerDps[4] = {131.0, 65.5, 32.8, 16.4};
constexpr double kAccelLsbPerG = 16384.0;

int16_t be16(const uint8_t * data)
{
  return static_cast<int16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
}

int i2c_write_reg(int fd, uint8_t address, uint8_t reg, uint8_t value)
{
  uint8_t buffer[2] = {reg, value};
  struct i2c_msg message;
  std::memset(&message, 0, sizeof(message));
  message.addr = address;
  message.flags = 0;
  message.len = 2;
  message.buf = buffer;
  struct i2c_rdwr_ioctl_data data;
  std::memset(&data, 0, sizeof(data));
  data.msgs = &message;
  data.nmsgs = 1;
  if (ioctl(fd, I2C_RDWR, &data) < 0) {
    return -errno;
  }
  return 0;
}

int i2c_read_regs(int fd, uint8_t address, uint8_t reg, uint8_t * out, int count)
{
  struct i2c_msg messages[2];
  std::memset(messages, 0, sizeof(messages));
  messages[0].addr = address;
  messages[0].flags = 0;
  messages[0].len = 1;
  messages[0].buf = &reg;
  messages[1].addr = address;
  messages[1].flags = I2C_M_RD;
  messages[1].len = static_cast<uint16_t>(count);
  messages[1].buf = out;
  struct i2c_rdwr_ioctl_data data;
  std::memset(&data, 0, sizeof(data));
  data.msgs = messages;
  data.nmsgs = 2;
  if (ioctl(fd, I2C_RDWR, &data) < 0) {
    return -errno;
  }
  return 0;
}
}  // namespace

Mpu6050I2cSource::Mpu6050I2cSource(Config config, common::NowFn now_fn)
: config_(std::move(config)), now_fn_(std::move(now_fn))
{
  if (!now_fn_) {
    now_fn_ = common::monotonic_now_ns;
  }
}

Mpu6050I2cSource::Mpu6050I2cSource()
: Mpu6050I2cSource(Config{}, common::monotonic_now_ns)
{
}

Mpu6050I2cSource::~Mpu6050I2cSource()
{
  close();
}

bool Mpu6050I2cSource::open(std::string & error)
{
  if (config_.gyro_fsr > 3 || config_.dlpf > 6) {
    error = "invalid MPU6050 gyro_fsr/dlpf configuration";
    return false;
  }
  close();
  const int fd = ::open(config_.device.c_str(), O_RDWR | O_CLOEXEC);
  if (fd < 0) {
    error = "open " + config_.device + ": " + std::strerror(errno);
    return false;
  }
  uint8_t who_am_i = 0;
  int status = i2c_read_regs(fd, config_.address, 0x75, &who_am_i, 1);
  if (status != 0) {
    error = "I2C read WHO_AM_I failed: " + std::string(std::strerror(-status));
    ::close(fd);
    return false;
  }
  if (who_am_i != 0x68 && who_am_i != 0x70 && who_am_i != 0x71) {
    error = "unexpected MPU6050 WHO_AM_I 0x" +
      std::to_string(static_cast<int>(who_am_i));
    ::close(fd);
    return false;
  }
  int write_error = 0;
  write_error |= i2c_write_reg(fd, config_.address, 0x6B, 0x01);
  write_error |= i2c_write_reg(fd, config_.address, 0x1A, config_.dlpf & 0x07);
  write_error |= i2c_write_reg(fd, config_.address, 0x1B, (config_.gyro_fsr & 0x03) << 3);
  write_error |= i2c_write_reg(fd, config_.address, 0x1C, 0x00);
  write_error |= i2c_write_reg(fd, config_.address, 0x19, config_.sample_rate_div);
  if (write_error != 0) {
    error = "MPU6050 register write failed";
    ::close(fd);
    return false;
  }
  usleep(50000);
  uint8_t gyro_config = 0;
  status = i2c_read_regs(fd, config_.address, 0x1B, &gyro_config, 1);
  if (status != 0 || (gyro_config & 0x18) != ((config_.gyro_fsr & 0x03) << 3)) {
    error = "MPU6050 gyro configuration readback mismatch";
    ::close(fd);
    return false;
  }
  fd_ = fd;
  have_previous_ = false;
  std::memset(previous_, 0, sizeof(previous_));
  return true;
}

void Mpu6050I2cSource::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  have_previous_ = false;
}

ImuReadResult Mpu6050I2cSource::read(ImuSample & sample, std::string & error)
{
  if (fd_ < 0) {
    error = "IMU device is not open";
    return ImuReadResult::kError;
  }
  uint8_t burst[14] = {};
  const int status = i2c_read_regs(fd_, config_.address, 0x3B, burst, 14);
  if (status != 0) {
    error = "I2C burst read failed: " + std::string(std::strerror(-status));
    return ImuReadResult::kError;
  }
  if (have_previous_ && std::memcmp(burst, previous_, sizeof(burst)) == 0) {
    return ImuReadResult::kNoData;
  }
  std::memcpy(previous_, burst, sizeof(burst));
  have_previous_ = true;

  const int fsr = config_.gyro_fsr & 0x03;
  const double gyro_lsb = kGyroLsbPerDps[fsr];
  sample = ImuSample{};
  sample.ts_mono_ns = now_fn_();
  sample.accel_g[0] = static_cast<double>(be16(burst)) / kAccelLsbPerG;
  sample.accel_g[1] = static_cast<double>(be16(burst + 2)) / kAccelLsbPerG;
  sample.accel_g[2] = static_cast<double>(be16(burst + 4)) / kAccelLsbPerG;
  sample.temp_c = static_cast<double>(be16(burst + 6)) / 340.0 + 36.53;
  sample.gyro_dps[0] = static_cast<double>(be16(burst + 8)) / gyro_lsb;
  sample.gyro_dps[1] = static_cast<double>(be16(burst + 10)) / gyro_lsb;
  sample.gyro_dps[2] = static_cast<double>(be16(burst + 12)) / gyro_lsb;
  return ImuReadResult::kSample;
}

ImuReader::ImuReader(
  std::unique_ptr<ImuSource> source, Config config, common::NowFn now_fn)
: source_(std::move(source)), config_(config), now_fn_(std::move(now_fn))
{
  if (!now_fn_) {
    now_fn_ = common::monotonic_now_ns;
  }
}

ImuReader::~ImuReader()
{
  stop();
}

void ImuReader::start()
{
  if (running_.exchange(true)) {
    return;
  }
  thread_ = std::thread([this]() {loop();});
}

void ImuReader::stop()
{
  if (!running_.exchange(false)) {
    return;
  }
  if (thread_.joinable()) {
    thread_.join();
  }
}

void ImuReader::loop()
{
  while (running_.load()) {
    poll_once(now_fn_());
    std::this_thread::sleep_for(
      std::chrono::nanoseconds(std::max<int64_t>(100'000, config_.poll_interval_ns)));
  }
}

bool ImuReader::poll_once(int64_t now_ns)
{
  if (now_ns <= 0) {
    now_ns = now_fn_();
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!source_) {
    errors_++;
    last_error_ = "IMU source is not configured";
    return false;
  }
  if (!open_) {
    if (now_ns < next_open_attempt_ns_) {
      return false;
    }
    std::string open_error;
    if (!source_->open(open_error)) {
      errors_++;
      last_error_ = open_error;
      next_open_attempt_ns_ = now_ns + std::max<int64_t>(0, config_.reopen_interval_ns);
      return false;
    }
    open_ = true;
    next_open_attempt_ns_ = 0;
    last_error_.clear();
  }
  ImuSample sample;
  std::string read_error;
  const ImuReadResult result = source_->read(sample, read_error);
  if (result == ImuReadResult::kSample) {
    if (sample.ts_mono_ns <= 0) {
      sample.ts_mono_ns = now_ns;
    }
    if (buffer_.push(sample)) {
      samples_received_++;
      return true;
    }
    return false;
  }
  if (result == ImuReadResult::kNoData) {
    return false;
  }
  errors_++;
  last_error_ = read_error;
  source_->close();
  open_ = false;
  next_open_attempt_ns_ = now_ns + std::max<int64_t>(0, config_.reopen_interval_ns);
  return false;
}

ImuHealth ImuReader::health(int64_t now_ns) const
{
  if (now_ns <= 0) {
    now_ns = now_fn_();
  }
  std::lock_guard<std::mutex> lock(mutex_);
  ImuHealth health;
  health.device_open = open_ && source_ && source_->is_open();
  health.samples = samples_received_;
  health.errors = errors_;
  health.last_error = last_error_;
  const ImuRateInfo rate = buffer_.rate_info(config_.rate_window_ns);
  health.rate_hz = rate.rate_hz;
  health.rate_span_ns = rate.span_ns;
  ImuSample latest_sample;
  if (buffer_.latest(latest_sample)) {
    health.last_sample_age_ns = std::max<int64_t>(0, now_ns - latest_sample.ts_mono_ns);
  }
  health.healthy = health.device_open &&
    health.samples > 0 &&
    health.last_sample_age_ns <= config_.dropout_timeout_ns &&
    rate.samples >= 2 &&
    rate.span_ns >= config_.min_rate_span_ns &&
    rate.rate_hz >= config_.min_rate_hz;
  return health;
}

std::vector<ImuSample> ImuReader::snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return buffer_.snapshot();
}

std::vector<ImuSample> ImuReader::samples_between(int64_t from_ns, int64_t to_ns) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<ImuSample> samples;
  buffer_.samples_between(from_ns, to_ns, samples);
  return samples;
}

bool ImuReader::latest(ImuSample & out) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return buffer_.latest(out);
}

ImuRateInfo ImuReader::rate_info() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return buffer_.rate_info(config_.rate_window_ns);
}

uint64_t ImuReader::samples_received() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return samples_received_;
}

uint64_t ImuReader::errors() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return errors_;
}

std::string ImuReader::last_error() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return last_error_;
}
}  // namespace robot_webrtc::av
