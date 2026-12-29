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

#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "encode_test_support.hpp"
#include "robot_webrtc/av/encode/encode_stage.hpp"
#include "robot_webrtc/av/encode/video_encoder.hpp"

namespace
{
using robot_webrtc::av::EncodeOutput;
using robot_webrtc::av::EncodeStage;
using robot_webrtc::av::EncodeStageConfig;
using robot_webrtc::av::EncodeStageStatus;
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::VideoAccessUnit;
using robot_webrtc::av::VideoEncoder;
using robot_webrtc::av::VideoEncoderConfig;
using robot_webrtc::av::VideoEncoderStats;
using robot_webrtc::av::test::TestFrameSource;
using robot_webrtc::av::test::waitUntil;

struct EncoderControl
{
  mutable std::mutex mutex;
  std::string name = "encoder";
  bool fail_open = false;
  bool fail_put = false;
  bool hold_outputs = false;
  int open_calls = 0;
  int put_calls = 0;
  int frames_emitted = 0;
};

class SharedEncoder : public VideoEncoder
{
public:
  explicit SharedEncoder(std::shared_ptr<EncoderControl> control)
  : control_(std::move(control)) {}

  const char * name() const override {return control_->name.c_str();}

  bool open(const VideoEncoderConfig & config, std::string & error) override
  {
    std::lock_guard<std::mutex> lock(control_->mutex);
    control_->open_calls++;
    if (control_->fail_open) {
      error = "injected open failure";
      return false;
    }
    config_ = config;
    open_ = true;
    return true;
  }

  bool reconfigure(const VideoEncoderConfig & config, std::string & error) override
  {
    std::lock_guard<std::mutex> lock(control_->mutex);
    (void)error;
    if (!open_) {
      error = "encoder not open";
      return false;
    }
    config_ = config;
    keyframe_requested_ = true;
    return true;
  }

  bool putFrame(const FrameLease & lease, std::string & error) override
  {
    std::lock_guard<std::mutex> lock(control_->mutex);
    control_->put_calls++;
    if (!open_) {
      error = "encoder not open";
      return false;
    }
    if (control_->fail_put) {
      error = "injected put failure";
      return false;
    }
    if (control_->hold_outputs) {
      return true;
    }
    VideoAccessUnit unit;
    unit.frame_id = lease.meta().frame_id;
    unit.sequence = lease.meta().sequence;
    unit.capture_ts_mono_ns = lease.meta().capture_ts_mono_ns;
    unit.keyframe = keyframe_requested_ || first_;
    first_ = false;
    keyframe_requested_ = false;
    unit.width = lease.meta().width;
    unit.height = lease.meta().height;
    unit.data.assign(16, 0x42);
    pending_.push_back(std::move(unit));
    submitted_++;
    return true;
  }

  bool pollAccessUnit(VideoAccessUnit & out) override
  {
    std::lock_guard<std::mutex> lock(control_->mutex);
    if (!open_ || control_->hold_outputs || pending_.empty()) {
      return false;
    }
    out = std::move(pending_.front());
    pending_.pop_front();
    control_->frames_emitted++;
    return true;
  }

  void requestKeyframe() override
  {
    std::lock_guard<std::mutex> lock(control_->mutex);
    keyframe_requested_ = true;
  }

  void close() override
  {
    std::lock_guard<std::mutex> lock(control_->mutex);
    open_ = false;
    pending_.clear();
  }

  bool is_open() const override
  {
    std::lock_guard<std::mutex> lock(control_->mutex);
    return open_;
  }

  uint32_t width() const override
  {
    std::lock_guard<std::mutex> lock(control_->mutex);
    return static_cast<uint32_t>(config_.width);
  }

  uint32_t height() const override
  {
    std::lock_guard<std::mutex> lock(control_->mutex);
    return static_cast<uint32_t>(config_.height);
  }

  VideoEncoderStats stats() const override
  {
    std::lock_guard<std::mutex> lock(control_->mutex);
    VideoEncoderStats stats;
    stats.frames_submitted = submitted_;
    stats.frames_encoded = control_->frames_emitted;
    stats.in_flight = pending_.size();
    return stats;
  }

private:
  std::shared_ptr<EncoderControl> control_;
  VideoEncoderConfig config_;
  bool open_ = false;
  bool keyframe_requested_ = true;
  bool first_ = true;
  uint64_t submitted_ = 0;
  std::deque<VideoAccessUnit> pending_;
};

VideoEncoderConfig software_profile()
{
  VideoEncoderConfig profile;
  profile.width = static_cast<int>(TestFrameSource::kWidth);
  profile.height = static_cast<int>(TestFrameSource::kHeight);
  profile.fps = 15;
  profile.bitrate_bps = 1'500'000;
  profile.gop_frames = 15;
  return profile;
}

struct Fixture
{
  std::atomic<int64_t> now{1'000'000'000LL};
  TestFrameSource source{16};
  std::shared_ptr<EncoderControl> primary = std::make_shared<EncoderControl>();
  std::shared_ptr<EncoderControl> fallback = std::make_shared<EncoderControl>();
  std::unique_ptr<EncodeStage> stage;

  Fixture()
  {
    primary->name = "mpp";
    fallback->name = "x264";
  }

  bool start(int64_t probe_interval_ns = 30'000'000'000LL)
  {
    EncodeStageConfig config;
    config.enabled = true;
    config.encoder.fps = 15;
    config.encoder.bitrate_bps = 2'000'000;
    config.encoder.gop_frames = 15;
    config.max_pending_frames = 2;
    config.max_queue_bytes = 1 << 20;
    config.fallback_enabled = true;
    config.software_profiles = {software_profile()};
    config.primary_failure_threshold = 3;
    config.primary_encode_timeout_ns = 1'000'000'000LL;
    config.recovery.probe_interval_ns = probe_interval_ns;
    config.recovery.probe_max_backoff_ns = 300'000'000'000LL;
    config.recovery.healthy_windows = 2;
    config.recovery.healthy_window_spacing_ns = 1'000'000'000LL;
    auto primary_ptr = primary;
    auto fallback_ptr = fallback;
    auto now_ptr = &now;
    stage = std::make_unique<EncodeStage>(
      config,
      [primary_ptr](std::string &) -> std::unique_ptr<VideoEncoder> {
        return std::make_unique<SharedEncoder>(primary_ptr);
      },
      [fallback_ptr](std::string &) -> std::unique_ptr<VideoEncoder> {
        return std::make_unique<SharedEncoder>(fallback_ptr);
      },
      [now_ptr]() {return now_ptr->load();});
    std::string error;
    return stage->start(error);
  }

  void offer(int64_t ts_ns)
  {
    FrameLease lease = source.acquire(ts_ns);
    ASSERT_TRUE(lease.valid());
    stage->offer(lease, now.load());
    lease = FrameLease();
  }
};

TEST(EncodeFallback, InitialPrimaryOpenFailureStartsSoftwareFallback)
{
  Fixture fixture;
  fixture.primary->fail_open = true;
  ASSERT_TRUE(fixture.start());
  const EncodeStageStatus status = fixture.stage->status();
  EXPECT_TRUE(status.fallback_active);
  EXPECT_FALSE(status.manual_hold);
  EXPECT_EQ(status.encoder_name, "x264");
  EXPECT_EQ(status.fallback_switches, 1u);
  EXPECT_FALSE(status.primary_error.empty());
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.fallback->open_calls >= 1;}));
  EncodeOutput output = fixture.stage->addOutput("viewer");
  fixture.offer(fixture.now.load());
  ASSERT_TRUE(
    waitUntil([&]() {return output.queue->sizeFrames() >= 1;}));
  EXPECT_TRUE(output.queue->pop() != nullptr);
  fixture.stage->stop();
}

TEST(EncodeFallback, RuntimeFailuresSwitchAndHealthyProbesRecoverPrimary)
{
  Fixture fixture;
  ASSERT_TRUE(fixture.start());
  EncodeOutput output = fixture.stage->addOutput("viewer");
  fixture.offer(fixture.now.load());
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.primary->frames_emitted >= 1;}));
  fixture.primary->fail_put = true;
  for (int i = 0; i < 6 &&
    !fixture.stage->status().fallback_active; ++i)
  {
    fixture.offer(fixture.now.fetch_add(33'000'000LL));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->status().fallback_active;}));
  fixture.offer(fixture.now.load() + 33'000'000LL);
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.fallback->frames_emitted >= 1;}));
  int primaries_before = 0;
  {
    std::lock_guard<std::mutex> lock(fixture.primary->mutex);
    primaries_before = fixture.primary->frames_emitted;
  }
  fixture.primary->fail_put = false;
  fixture.now.fetch_add(31'000'000'000LL);
  fixture.offer(fixture.now.load());
  ASSERT_TRUE(waitUntil([&]() {
      return fixture.stage->status().primary_probe_successes >= 1;
  }));
  fixture.now.fetch_add(2'000'000'000LL);
  fixture.offer(fixture.now.load());
  ASSERT_TRUE(
    waitUntil([&]() {
      const EncodeStageStatus s = fixture.stage->status();
      return !s.fallback_active && s.primary_recoveries >= 1;
    }))
    << "status: " << fixture.stage->status().error;
  const EncodeStageStatus status = fixture.stage->status();
  EXPECT_EQ(status.encoder_name, "mpp");
  fixture.offer(fixture.now.load() + 33'000'000LL);
  ASSERT_TRUE(waitUntil([&]() {
      std::lock_guard<std::mutex> lock(fixture.primary->mutex);
      return fixture.primary->frames_emitted > primaries_before;
  }));
  fixture.stage->stop();
}

TEST(EncodeFallback, ManualHoldPausesProbeAndRetryRecovers)
{
  Fixture fixture;
  fixture.primary->fail_open = true;
  ASSERT_TRUE(fixture.start(30'000'000'000LL));
  ASSERT_TRUE(waitUntil([&]() {return fixture.stage->status().fallback_active;}));
  fixture.offer(fixture.now.load());
  std::string error;
  EXPECT_TRUE(fixture.stage->apply_manual_action("hold", "mpp", error));
  EXPECT_TRUE(fixture.stage->status().manual_hold);
  const int opens_before = fixture.primary->open_calls;
  fixture.primary->fail_open = false;
  fixture.now.fetch_add(120'000'000'000LL);
  fixture.offer(fixture.now.load());
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  EXPECT_EQ(fixture.primary->open_calls, opens_before);
  EXPECT_TRUE(fixture.stage->status().fallback_active);

  EXPECT_TRUE(fixture.stage->apply_manual_action("retry", "mpp", error));
  fixture.offer(fixture.now.load() + 33'000'000LL);
  ASSERT_TRUE(waitUntil([&]() {
      return fixture.stage->status().primary_probe_successes >= 1;
  }));
  fixture.now.fetch_add(2'000'000'000LL);
  fixture.offer(fixture.now.load());
  ASSERT_TRUE(waitUntil([&]() {
      return !fixture.stage->status().fallback_active;
  }));
  EXPECT_FALSE(fixture.stage->status().manual_hold);
  fixture.stage->stop();
}

TEST(EncodeFallback, EncodeTimeoutSwitchesToSoftwareFallback)
{
  Fixture fixture;
  ASSERT_TRUE(fixture.start());
  fixture.primary->hold_outputs = true;
  fixture.offer(fixture.now.load());
  ASSERT_TRUE(waitUntil([&]() {
      return fixture.stage->stats().pending_submit_depth >= 1;
  }));
  fixture.now.fetch_add(1'100'000'000LL);
  ASSERT_TRUE(waitUntil([&]() {
      return fixture.stage->status().fallback_active;
  }));
  const EncodeStageStatus status = fixture.stage->status();
  EXPECT_EQ(status.encoder_name, "x264");
  EXPECT_NE(status.primary_error.find("timeout"), std::string::npos);
  fixture.stage->stop();
}
}  // namespace
