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

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

namespace robot_webrtc::av
{
// One MPU6050 sample.  Timestamps are CLOCK_MONOTONIC captured after the
// 14-byte I2C burst; gyroscope values are in dps and accelerometer values in g
// before any calibration bias is applied.
struct ImuSample
{
  int64_t ts_mono_ns = 0;
  double gyro_dps[3] = {0.0, 0.0, 0.0};
  double accel_g[3] = {0.0, 0.0, 0.0};
  double temp_c = 0.0;
};

struct ImuRateInfo
{
  double rate_hz = 0.0;
  int64_t span_ns = 0;
  size_t samples = 0;
};

// Time-ordered ring of recent IMU samples plus rate/health calculations.
// Not thread-safe; ImuReader guards its instance.
class ImuBuffer
{
public:
  explicit ImuBuffer(size_t capacity = 1024);

  // Appends a sample.  Samples that are not strictly newer than the newest
  // stored sample are rejected so integration never sees time going backwards.
  bool push(const ImuSample & sample);
  void clear();

  size_t size() const {return samples_.size();}
  bool empty() const {return samples_.empty();}
  size_t capacity() const {return capacity_;}
  bool latest(ImuSample & out) const;
  int64_t last_ts_mono_ns() const;
  // Statistics over the most recent window (relative to the newest sample).
  ImuRateInfo rate_info(int64_t window_ns) const;
  // Copies samples whose timestamp falls within [from_ns, to_ns].
  void samples_between(int64_t from_ns, int64_t to_ns, std::vector<ImuSample> & out) const;
  // Copies every retained sample in ascending timestamp order.
  std::vector<ImuSample> snapshot() const;

private:
  size_t capacity_ = 1024;
  std::deque<ImuSample> samples_;
};

struct ImuHealth
{
  bool device_open = false;
  bool healthy = false;
  double rate_hz = 0.0;
  int64_t rate_span_ns = 0;
  int64_t last_sample_age_ns = 0;
  uint64_t samples = 0;
  uint64_t errors = 0;
  std::string last_error;
};
}  // namespace robot_webrtc::av
