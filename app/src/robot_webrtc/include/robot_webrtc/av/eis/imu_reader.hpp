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
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "robot_webrtc/av/eis/imu.hpp"
#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{
enum class ImuReadResult
{
  kSample,
  kNoData,
  kError,
};

// Device seam for the IMU reader: a real MPU6050 over direct I2C in
// production, a scripted fake in host tests.
class ImuSource
{
public:
  virtual ~ImuSource() = default;
  virtual bool open(std::string & error) = 0;
  virtual void close() = 0;
  virtual bool is_open() const = 0;
  virtual ImuReadResult read(ImuSample & sample, std::string & error) = 0;
};

// Direct MPU6050 access on /dev/i2c-3 0x68 (see
// tools/webrtc/media/eis_calibration_record.json for the measured register
// configuration: 1 kHz ODR, DLPF_CFG=3, gyro +-500 dps, accel +-2 g).
class Mpu6050I2cSource : public ImuSource
{
public:
  struct Config
  {
    std::string device = "/dev/i2c-3";
    uint8_t address = 0x68;
    uint8_t gyro_fsr = 1;       // 0..3 -> +-250/500/1000/2000 dps
    uint8_t dlpf = 3;           // 0..6
    uint8_t sample_rate_div = 0;  // 0 -> 1 kHz ODR
  };

  explicit Mpu6050I2cSource(
    Config config, common::NowFn now_fn = common::monotonic_now_ns);
  Mpu6050I2cSource();
  ~Mpu6050I2cSource() override;

  bool open(std::string & error) override;
  void close() override;
  bool is_open() const override {return fd_ >= 0;}
  ImuReadResult read(ImuSample & sample, std::string & error) override;

private:
  Config config_;
  common::NowFn now_fn_;
  int fd_ = -1;
  bool have_previous_ = false;
  uint8_t previous_[14] = {};
};

// Owns the IMU source, a background poll loop and the recent-sample buffer.
// Samples are timestamped on CLOCK_MONOTONIC after the I2C burst; the capture
// SOF timestamp uses the same clock.  The calibrated time_offset_sec is what
// aligns the two streams: camera_time = gyro_timestamp - time_offset_sec.
class ImuReader
{
public:
  struct Config
  {
    uint8_t address = 0x68;
    uint8_t gyro_fsr = 1;
    uint8_t dlpf = 3;
    uint8_t sample_rate_div = 0;
    double min_rate_hz = 200.0;
    int64_t rate_window_ns = 500'000'000;
    int64_t min_rate_span_ns = 250'000'000;
    int64_t dropout_timeout_ns = 200'000'000;
    int64_t reopen_interval_ns = 1'000'000'000;
    int64_t poll_interval_ns = 1'000'000;
  };

  ImuReader(
    std::unique_ptr<ImuSource> source, Config config, common::NowFn now_fn);
  ~ImuReader();
  ImuReader(const ImuReader &) = delete;
  ImuReader & operator=(const ImuReader &) = delete;

  void start();
  void stop();
  bool running() const {return running_.load();}

  // Performs one open/read attempt.  Returns true when a new sample was added.
  bool poll_once(int64_t now_ns);
  ImuHealth health(int64_t now_ns) const;
  std::vector<ImuSample> snapshot() const;
  std::vector<ImuSample> samples_between(int64_t from_ns, int64_t to_ns) const;
  bool latest(ImuSample & out) const;
  ImuRateInfo rate_info() const;
  uint64_t samples_received() const;
  uint64_t errors() const;
  std::string last_error() const;

private:
  void loop();

  std::unique_ptr<ImuSource> source_;
  Config config_;
  common::NowFn now_fn_;
  mutable std::mutex mutex_;
  ImuBuffer buffer_;
  bool open_ = false;
  uint64_t samples_received_ = 0;
  uint64_t errors_ = 0;
  std::string last_error_;
  int64_t next_open_attempt_ns_ = 0;
  std::atomic<bool> running_{false};
  std::thread thread_;
};
}  // namespace robot_webrtc::av
