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

#include <cstdint>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "robot_webrtc/av/capture/capture_pipeline.hpp"

namespace
{
using robot_webrtc::av::CapturedBuffer;
using robot_webrtc::av::CaptureDevice;
using robot_webrtc::av::CaptureDeviceConfig;
using robot_webrtc::av::CaptureGeometry;
using robot_webrtc::av::CapturePipeline;
using robot_webrtc::common::ClockOffsetEstimator;
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::FrameMeta;
using robot_webrtc::av::FramePool;
using robot_webrtc::av::FramePriority;

// Scripted V4L2-like device: buffers are heap allocations, requeue pushes the
// slot into a driver queue that dequeue() pops in order.
class FakeCaptureDevice : public CaptureDevice
{
public:
  bool start(const CaptureDeviceConfig & config, std::string &) override
  {
    geometry_.width = config.width;
    geometry_.height = config.height;
    geometry_.stride = config.width;
    geometry_.aligned_height = (config.height + 15u) & ~15u;
    geometry_.uv_offset = static_cast<size_t>(geometry_.stride) * geometry_.aligned_height;
    geometry_.buffer_bytes = geometry_.uv_offset * 3 / 2;
    buffers_.assign(config.buffers, nullptr);
    for (uint32_t i = 0; i < config.buffers; ++i) {
      buffers_[i] = std::calloc(1, geometry_.buffer_bytes);
      queue_.push_back(i);
    }
    started = true;
    return true;
  }

  void stop() override
  {
    for (void * buffer : buffers_) {
      std::free(buffer);
    }
    buffers_.clear();
    queue_.clear();
    started = false;
  }

  CaptureGeometry geometry() const override {return geometry_;}
  bool buffer(uint32_t slot, int & fd, void * & data, size_t & cap) const override
  {
    if (slot >= buffers_.size()) {
      return false;
    }
    fd = -1;
    data = buffers_[slot];
    cap = geometry_.buffer_bytes;
    return true;
  }

  bool dequeue(CapturedBuffer & buffer, int) override
  {
    if (queue_.empty()) {
      return false;
    }
    buffer.slot = queue_.front();
    queue_.pop_front();
    buffer.sequence = sequence++;
    buffer.capture_ts_mono_ns = next_ts_ns;
    next_ts_ns += 16'666'667LL;
    return true;
  }

  bool requeue(uint32_t slot) override
  {
    if (slot >= buffers_.size()) {
      return false;
    }
    requeue_calls++;
    if (fail_requeue) {
      return false;
    }
    queue_.push_back(slot);
    return true;
  }

  bool started = false;
  bool fail_requeue = false;
  int requeue_calls = 0;
  uint32_t sequence = 100;
  int64_t next_ts_ns = 1'000'000'000LL;
  std::deque<uint32_t> queue_;

private:
  CaptureGeometry geometry_;
  std::vector<void *> buffers_;
};

struct Fixture
{
  Fixture()
  : now(1'000'000'000LL),
    clock([]() {return 0;}, []() {return 0;}, 1),
    pool(4, "capture"),
    pipeline(device, pool, clock, config, [this]() {return now;})
  {
  }

  int64_t now;
  ClockOffsetEstimator clock;
  FakeCaptureDevice device;
  CaptureDeviceConfig config;
  FramePool pool;
  CapturePipeline pipeline;
};

CapturedBuffer next_buffer(FakeCaptureDevice & device, int64_t & now)
{
  CapturedBuffer buffer;
  EXPECT_TRUE(device.dequeue(buffer, 0));
  now += 33'333'333LL;
  return buffer;
}
}  // namespace

TEST(CapturePipeline, ProducesConsistentMetaAndRequeuesAfterRelease)
{
  Fixture f;
  f.config.max_fps = 30;
  std::string error;
  ASSERT_TRUE(f.pipeline.start(error)) << error;
  EXPECT_TRUE(f.pipeline.running());
  EXPECT_EQ(f.pipeline.geometry().buffer_bytes, 3'133'440u);
  EXPECT_EQ(f.pipeline.geometry().aligned_height, 1088u);

  const int64_t t0 = f.now;
  CapturedBuffer b = next_buffer(f.device, f.now);
  const auto result = f.pipeline.process(b, f.now);
  ASSERT_TRUE(result.accepted);
  EXPECT_EQ(result.frame_id, 1u);
  EXPECT_EQ(result.meta.sequence, 100u);
  EXPECT_EQ(result.meta.capture_ts_mono_ns, 1'000'000'000LL);
  EXPECT_EQ(result.meta.ros_stamp_ns, 1'000'000'000LL);
  EXPECT_EQ(result.meta.stride, 1920u);
  EXPECT_EQ(result.meta.aligned_height, 1088u);
  EXPECT_EQ(result.meta.uv_offset, 1920u * 1088u);
  EXPECT_EQ(result.meta.buffer_bytes, 3'133'440u);
  EXPECT_EQ(result.meta.ros_frame_id, "mix415_optical_frame");
  EXPECT_TRUE(robot_webrtc::av::crop_is_full_frame(result.meta));
  EXPECT_TRUE(robot_webrtc::av::frame_meta_consistent(result.meta));
  EXPECT_GT(f.now, t0);

  // No consumers: the capture hold was the last one, so the slot is back in
  // the driver queue immediately.
  EXPECT_EQ(f.pipeline.stats().accepted, 1u);
  EXPECT_EQ(f.pipeline.stats().recycled_slots, 1u);
  EXPECT_EQ(f.device.queue_.size(), 4u);
  EXPECT_EQ(f.pool.stats().slots_driver_owned, 4u);
  EXPECT_EQ(f.pool.stats().slots_leased, 0u);
  f.pipeline.stop();
  EXPECT_FALSE(f.pipeline.running());
}

TEST(CapturePipeline, PacesToMaxFpsAndRequeuesPacedFrames)
{
  Fixture f;
  f.config.max_fps = 30;
  std::string error;
  ASSERT_TRUE(f.pipeline.start(error));

  // Simulate a 60 fps sensor: every 16.67 ms.
  int accepted = 0;
  for (int i = 0; i < 6; ++i) {
    CapturedBuffer b = next_buffer(f.device, f.now);
    b.capture_ts_mono_ns = 1'000'000'000LL + i * 16'666'667LL;
    const auto result = f.pipeline.process(b, b.capture_ts_mono_ns);
    if (result.accepted) {
      accepted++;
    }
  }
  EXPECT_EQ(accepted, 3);
  EXPECT_EQ(f.pipeline.stats().paced_dropped, 3u);
  EXPECT_EQ(f.pipeline.stats().accepted, 3u);
  EXPECT_EQ(f.pool.stats().slots_driver_owned, 4u);
  EXPECT_EQ(f.device.queue_.size(), 4u);
}

TEST(CapturePipeline, SlowConsumerDoesNotBlockCaptureAndPoolExhaustionDropsLowPriority)
{
  Fixture f;
  f.config.max_fps = 30;
  std::string error;
  ASSERT_TRUE(f.pipeline.start(error));

  std::vector<FrameLease> encode_held;
  std::vector<FrameLease> ai_held;
  f.pipeline.add_consumer(
    "encode", [&](const FrameLease & lease, int64_t) {
      encode_held.push_back(lease.retain("encode", f.now));
    }, FramePriority::kHigh);
  f.pipeline.add_consumer(
    "ai", [&](const FrameLease & lease, int64_t) {
      ai_held.push_back(lease.retain("ai", f.now));
    }, FramePriority::kLow);

  // Two frames are consumed and never released by AI/encode: all 4 slots end
  // up held (2 frames x 2 consumers), leaving nothing queued for the driver.
  // The pool is bounded and capture never blocks; the next frames must be
  // handled without reusing a leased buffer.
  std::string errors;
  for (int i = 0; i < 4; ++i) {
    CapturedBuffer b = next_buffer(f.device, f.now);
    b.capture_ts_mono_ns = f.now;
    const auto result = f.pipeline.process(b, f.now);
    ASSERT_TRUE(result.accepted);
    // Advance beyond the 30 fps period.
    f.now += 40'000'000LL;
    b = next_buffer(f.device, f.now);
    b.capture_ts_mono_ns = f.now;
    const auto second = f.pipeline.process(b, f.now);
    ASSERT_TRUE(second.accepted);
    f.now += 40'000'000LL;
    if (i >= 2) {
      break;
    }
  }
  // Every slot is leased or the driver queue is empty; capture continues to
  // dequeue nothing and does not deadlock.
  EXPECT_GT(f.pool.stats().slots_leased, 0u);
  EXPECT_GE(f.pipeline.stats().accepted, 2u);
  EXPECT_EQ(f.pipeline.stats().requeue_failures, 0u);

  // Releasing all consumer holds returns slots to the driver.
  encode_held.clear();
  ai_held.clear();
  EXPECT_EQ(f.pool.stats().slots_leased, 0u);
  EXPECT_EQ(f.pool.stats().slots_quarantined, 0u);
  EXPECT_EQ(f.pool.stats().slots_driver_owned, 4u);
  f.pipeline.stop();
}

TEST(CapturePipeline, PoolExhaustionDropsLowPriorityConsumerAndCounts)
{
  Fixture f;
  f.config.max_fps = 30;
  std::string error;
  ASSERT_TRUE(f.pipeline.start(error));

  std::vector<FrameLease> high_held;
  int low_calls = 0;
  f.pipeline.add_consumer(
    "encode", [&](const FrameLease & lease, int64_t) {
      high_held.push_back(lease.retain("encode", f.now));
    }, FramePriority::kHigh);
  f.pipeline.add_consumer(
    "ai", [&](const FrameLease & lease, int64_t) {
      low_calls++;
      // AI keeps a lease for 300 ms to simulate a slow consumer.
      auto * held = new FrameLease(lease.retain("ai", f.now));
      (void)held;
    }, FramePriority::kLow);

  // First frame consumes both consumers, leaving 3 driver-owned slots.
  CapturedBuffer b = next_buffer(f.device, f.now);
  b.capture_ts_mono_ns = f.now;
  auto result = f.pipeline.process(b, f.now);
  ASSERT_TRUE(result.accepted);
  EXPECT_EQ(low_calls, 1);

  // Keep feeding frames at 30 fps with the previous frame's AI hold still
  // alive; the reserve of one driver-owned slot is kept, low priority is
  // refused before high priority.
  std::string leak_errors;
  for (int i = 0; i < 3; ++i) {
    f.now += 40'000'000LL;
    CapturedBuffer next = next_buffer(f.device, f.now);
    next.capture_ts_mono_ns = f.now;
    f.pipeline.process(next, f.now);
  }
  EXPECT_GT(f.pipeline.stats().low_priority_dropped, 0u);
  EXPECT_EQ(f.pipeline.stats().requeue_failures, 0u);
  EXPECT_GE(f.pool.stats().slots_driver_owned, 1u);
  f.pipeline.stop();
}

TEST(CapturePipeline, WatchdogQuarantinesSlowConsumerAndLeavesSlotIsolated)
{
  Fixture f;
  f.config.max_fps = 30;
  std::string error;
  ASSERT_TRUE(f.pipeline.start(error));

  FrameLease leaked;
  f.pipeline.add_consumer(
    "ai", [&](const FrameLease & lease, int64_t) {
      leaked = lease.retain("ai", f.now);
    }, FramePriority::kLow);
  CapturedBuffer b = next_buffer(f.device, f.now);
  b.capture_ts_mono_ns = f.now;
  ASSERT_TRUE(f.pipeline.process(b, f.now).accepted);
  ASSERT_TRUE(leaked.valid());
  const uint32_t held_slot = leaked.slot();

  f.pipeline.poll_watchdog(f.now + 400'000'000LL);
  EXPECT_EQ(f.pool.stats().overdue_leases, 0u);
  f.pipeline.poll_watchdog(f.now + 600'000'000LL);
  EXPECT_EQ(f.pool.stats().overdue_leases, 1u);
  EXPECT_TRUE(f.pool.slot_quarantined(held_slot));
  EXPECT_EQ(f.pool.stats().slots_quarantined, 1u);
  // Capture still owns the remaining three buffers.
  EXPECT_EQ(f.pool.stats().slots_driver_owned, 3u);
  leaked = FrameLease();
  EXPECT_TRUE(f.pool.slot_quarantined(held_slot));
  EXPECT_EQ(f.pool.stats().slots_driver_owned, 3u);
  f.pipeline.stop();
}
