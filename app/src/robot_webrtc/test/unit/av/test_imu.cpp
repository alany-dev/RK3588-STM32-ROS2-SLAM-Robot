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
#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/av/eis/imu.hpp"
#include "robot_webrtc/av/eis/imu_reader.hpp"

namespace
{
using robot_webrtc::av::ImuBuffer;
using robot_webrtc::av::ImuReadResult;
using robot_webrtc::av::ImuReader;
using robot_webrtc::av::ImuSample;
using robot_webrtc::av::ImuSource;

ImuSample sample_at(int64_t ts, double gx = 0.0)
{
  ImuSample sample;
  sample.ts_mono_ns = ts;
  sample.gyro_dps[0] = gx;
  return sample;
}

class FakeSource : public ImuSource
{
public:
  bool open_error = false;
  int open_calls = 0;
  int read_errors = 0;
  bool open_now = false;
  std::vector<ImuSample> samples;
  size_t index = 0;

  bool open(std::string & error) override
  {
    open_calls++;
    if (open_error) {
      error = "fake open failure";
      return false;
    }
    open_now = true;
    return true;
  }
  void close() override {open_now = false;}
  bool is_open() const override {return open_now;}
  ImuReadResult read(ImuSample & sample, std::string & error) override
  {
    if (read_errors > 0) {
      read_errors--;
      error = "fake read failure";
      return ImuReadResult::kError;
    }
    if (index >= samples.size()) {
      return ImuReadResult::kNoData;
    }
    sample = samples[index++];
    return ImuReadResult::kSample;
  }
};

ImuReader::Config reader_config()
{
  ImuReader::Config config;
  config.min_rate_hz = 200.0;
  config.rate_window_ns = 500'000'000;
  config.min_rate_span_ns = 200'000'000;
  config.dropout_timeout_ns = 200'000'000;
  config.reopen_interval_ns = 1'000'000'000;
  return config;
}

TEST(ImuBuffer, RejectsOutOfOrderSamplesAndComputesRate)
{
  ImuBuffer buffer(8);
  EXPECT_TRUE(buffer.push(sample_at(0)));
  EXPECT_FALSE(buffer.push(sample_at(0)));
  EXPECT_FALSE(buffer.push(sample_at(-1)));
  for (int i = 1; i <= 5; ++i) {
    EXPECT_TRUE(buffer.push(sample_at(i * 5'000'000LL)));
  }
  EXPECT_EQ(buffer.size(), 6u);
  const auto rate = buffer.rate_info(500'000'000);
  EXPECT_EQ(rate.samples, 6u);
  EXPECT_NEAR(rate.rate_hz, 200.0, 1e-6);
  EXPECT_EQ(rate.span_ns, 25'000'000);
  std::vector<ImuSample> middle;
  buffer.samples_between(5'000'000, 15'000'000, middle);
  ASSERT_EQ(middle.size(), 3u);
  EXPECT_EQ(middle.front().ts_mono_ns, 5'000'000);
  EXPECT_EQ(middle.back().ts_mono_ns, 15'000'000);
}

TEST(ImuReader, ReportsHealthyRateAndDropout)
{
  auto source = std::make_unique<FakeSource>();
  for (int i = 0; i <= 600; ++i) {
    source->samples.push_back(sample_at(1'000'000'000LL + i * 1'700'000LL));
  }
  ImuReader reader(std::move(source), reader_config(), []() {return 0LL;});
  for (int i = 0; i < 20; ++i) {
    reader.poll_once(1'200'000'000LL);
  }
  // 20 samples only span ~32 ms, below the minimum rate window span.
  EXPECT_FALSE(reader.health(1'200'000'000LL).healthy);
  for (int i = 0; i < 180; ++i) {
    reader.poll_once(1'500'000'000LL);
  }
  const auto health = reader.health(1'500'000'000LL);
  EXPECT_TRUE(health.healthy);
  EXPECT_NEAR(health.rate_hz, 588.235, 1.0);
  EXPECT_TRUE(health.device_open);
  EXPECT_EQ(health.samples, 200u);
  const auto stale = reader.health(2'000'000'000LL);
  EXPECT_FALSE(stale.healthy);
  EXPECT_GT(stale.last_sample_age_ns, 200'000'000);
}

TEST(ImuReader, LowRateIsUnhealthyAndReadErrorReopens)
{
  auto source_raw = std::make_unique<FakeSource>();
  FakeSource * source = source_raw.get();
  for (int i = 0; i <= 30; ++i) {
    source->samples.push_back(sample_at(i * 40'000'000LL));
  }
  ImuReader reader(std::move(source_raw), reader_config(), []() {return 0LL;});
  for (int i = 0; i < 25; ++i) {
    reader.poll_once(1'500'000'000LL);
  }
  auto health = reader.health(1'500'000'000LL);
  EXPECT_FALSE(health.healthy);
  EXPECT_LT(health.rate_hz, 200.0);
  EXPECT_EQ(health.errors, 0u);

  FakeSource * reopen_source = new FakeSource();
  reopen_source->open_error = true;
  std::unique_ptr<FakeSource> reopen_raw(reopen_source);
  ImuReader failing(std::move(reopen_raw), reader_config(), []() {return 0LL;});
  EXPECT_FALSE(failing.poll_once(10'000'000LL));
  EXPECT_EQ(failing.errors(), 1u);
  EXPECT_FALSE(failing.health(10'000'000LL).device_open);
  EXPECT_FALSE(failing.poll_once(20'000'000LL));
  EXPECT_EQ(reopen_source->open_calls, 1);
  EXPECT_FALSE(failing.poll_once(1'020'000'000LL));
  EXPECT_EQ(reopen_source->open_calls, 2);
}
}  // namespace
