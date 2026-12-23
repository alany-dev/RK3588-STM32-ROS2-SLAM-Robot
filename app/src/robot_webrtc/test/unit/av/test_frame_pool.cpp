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
#include <vector>

#include "robot_webrtc/av/frame/frame_meta.hpp"
#include "robot_webrtc/av/frame/frame_pool.hpp"

namespace
{
using robot_webrtc::av::ConsumerHealth;
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::FrameMeta;
using robot_webrtc::av::FramePool;
using robot_webrtc::av::FramePoolStats;
using robot_webrtc::av::FramePriority;

FrameMeta meta(uint64_t frame_id)
{
  FrameMeta m;
  m.frame_id = frame_id;
  m.sequence = frame_id;
  m.width = 1920;
  m.height = 1080;
  m.stride = 1920;
  m.aligned_height = 1088;
  m.uv_offset = 1920u * 1088u;
  m.buffer_bytes = m.uv_offset * 3 / 2;
  return m;
}

const ConsumerHealth * find_health(
  const std::vector<ConsumerHealth> & health, const std::string & name)
{
  for (const auto & entry : health) {
    if (entry.name == name) {
      return &entry;
    }
  }
  return nullptr;
}
}  // namespace

TEST(FramePool, CopiesShareOneHoldAndRetainCreatesAnother)
{
  FramePool pool(2, "test");
  FrameLease first = pool.begin_frame(0, meta(1), "capture", 0);
  ASSERT_TRUE(first.valid());
  EXPECT_EQ(first.slot(), 0u);
  EXPECT_EQ(first.meta().frame_id, 1u);
  EXPECT_EQ(first.consumer(), "capture");

  {
    FrameLease copy = first;
    EXPECT_EQ(pool.stats().leases_created, 1u);
    EXPECT_FALSE(pool.slot_free(0));
  }
  EXPECT_FALSE(pool.slot_free(0));

  FrameLease encode = first.retain("encode", 0);
  ASSERT_TRUE(encode.valid());
  EXPECT_EQ(pool.stats().leases_created, 2u);
  EXPECT_EQ(pool.stats().slots_leased, 1u);
  EXPECT_EQ(pool.stats().leases_released, 0u);

  first = FrameLease();
  EXPECT_EQ(pool.stats().leases_released, 1u);
  EXPECT_FALSE(pool.slot_free(0));
  encode = FrameLease();
  EXPECT_EQ(pool.stats().leases_released, 2u);
  EXPECT_TRUE(pool.slot_free(0));
  EXPECT_EQ(pool.stats().slots_free, 2u);
  EXPECT_EQ(pool.stats().slots_leased, 0u);
}

TEST(FramePool, AcquireExhaustionIsCountedAndPriorityReserveIsHonoured)
{
  FramePool pool(3, "test");
  pool.set_high_priority_reserve(1);
  FrameLease low1 = pool.acquire(meta(1), "ai", 0, FramePriority::kLow);
  FrameLease low2 = pool.acquire(meta(2), "ai", 0, FramePriority::kLow);
  ASSERT_TRUE(low1.valid());
  ASSERT_TRUE(low2.valid());
  FrameLease refused = pool.acquire(meta(3), "ai", 0, FramePriority::kLow);
  EXPECT_FALSE(refused.valid());
  EXPECT_EQ(pool.stats().acquire_dropped_low_priority, 1u);
  EXPECT_EQ(pool.stats().acquire_exhausted, 0u);

  FrameLease high = pool.acquire(meta(4), "encode", 0, FramePriority::kHigh);
  ASSERT_TRUE(high.valid());
  FrameLease exhausted = pool.acquire(meta(5), "encode", 0, FramePriority::kHigh);
  EXPECT_FALSE(exhausted.valid());
  EXPECT_EQ(pool.stats().acquire_exhausted, 1u);
  EXPECT_EQ(pool.stats().acquire_ok, 3u);

  low1 = FrameLease();
  low2 = FrameLease();
  high = FrameLease();
  EXPECT_EQ(pool.free_slots(), 3u);
}

TEST(FramePool, DriverOwnedSlotsAreNotAcquirable)
{
  FramePool pool(2, "capture");
  pool.set_slot_driver_owned(0, true);
  pool.set_slot_driver_owned(1, true);
  EXPECT_FALSE(pool.slot_free(0));
  EXPECT_TRUE(pool.slot_driver_owned(0));
  EXPECT_EQ(pool.stats().slots_driver_owned, 2u);

  FrameLease lease = pool.acquire(meta(1), "ai", 0, FramePriority::kHigh);
  EXPECT_FALSE(lease.valid());
  EXPECT_EQ(pool.stats().acquire_exhausted, 1u);

  EXPECT_TRUE(pool.take_from_driver(0));
  EXPECT_FALSE(pool.take_from_driver(0));
  lease = pool.begin_frame(0, meta(2), "capture", 0);
  ASSERT_TRUE(lease.valid());
  lease = FrameLease();
  EXPECT_TRUE(pool.slot_free(0));
}

TEST(FramePool, ReleaseCallbackRunsOnceAfterLastHold)
{
  FramePool pool(1, "capture");
  int calls = 0;
  pool.set_release_callback(
    [&](uint32_t slot) {
      calls++;
      EXPECT_EQ(slot, 0u);
      EXPECT_TRUE(pool.mark_driver_owned(slot));
    });
  FrameLease capture = pool.begin_frame(0, meta(1), "capture", 0);
  FrameLease consumer = capture.retain("encode", 0);
  capture = FrameLease();
  EXPECT_EQ(calls, 0);
  consumer = FrameLease();
  EXPECT_EQ(calls, 1);
  EXPECT_TRUE(pool.slot_driver_owned(0));
  EXPECT_FALSE(pool.slot_free(0));
  EXPECT_EQ(pool.stats().slots_releasing, 0u);
}

TEST(FramePool, WatchdogMarksOverdueQuarantinesAndRecoversConsumer)
{
  FramePool pool(2, "capture");
  int overdue_calls = 0;
  pool.set_overdue_callback(
    [&](const std::string & consumer, uint64_t frame_id,
    int64_t age_ns, int64_t now_ns) {
      overdue_calls++;
      EXPECT_EQ(consumer, "ai");
      EXPECT_EQ(frame_id, 9u);
      EXPECT_EQ(age_ns, 500'000'001LL);
      EXPECT_EQ(now_ns, 500'000'001LL);
    });
  FrameLease capture = pool.begin_frame(0, meta(9), "capture", 0);
  FrameLease slow = capture.retain("ai", 0);
  capture = FrameLease();

  pool.poll_watchdog(499'999'999LL);
  EXPECT_EQ(pool.stats().overdue_leases, 0u);
  pool.poll_watchdog(500'000'000LL);
  EXPECT_EQ(pool.stats().overdue_leases, 0u);
  pool.poll_watchdog(500'000'001LL);
  EXPECT_EQ(pool.stats().overdue_leases, 1u);
  EXPECT_EQ(overdue_calls, 1);
  EXPECT_TRUE(pool.slot_quarantined(0));
  EXPECT_EQ(pool.stats().slots_quarantined, 1u);
  EXPECT_FALSE(pool.slot_free(0));

  const auto health = pool.consumer_health();
  const auto * ai = find_health(health, "ai");
  ASSERT_NE(ai, nullptr);
  EXPECT_TRUE(ai->unhealthy);
  EXPECT_EQ(ai->outstanding, 1u);
  EXPECT_EQ(ai->overdue, 1u);
  EXPECT_EQ(ai->oldest_hold_ns, 500'000'001LL);

  // Further polls do not double count.
  pool.poll_watchdog(900'000'000LL);
  EXPECT_EQ(pool.stats().overdue_leases, 1u);
  EXPECT_EQ(overdue_calls, 1);

  // A quarantined slot cannot be re-leased or retained.
  EXPECT_FALSE(slow.retain("encode", 0).valid());
  EXPECT_EQ(pool.begin_frame(0, meta(10), "capture", 900'000'000LL).valid(), false);

  // The unhealthy consumer is skipped on other slots until it releases all
  // outstanding holds.
  pool.set_slot_driver_owned(1, false);
  EXPECT_FALSE(pool.begin_frame(1, meta(11), "ai", 900'000'000LL).valid());
  EXPECT_EQ(pool.stats().skipped_unhealthy, 1u);

  slow = FrameLease();
  const auto health_after = pool.consumer_health();
  const auto * ai_after = find_health(health_after, "ai");
  ASSERT_NE(ai_after, nullptr);
  EXPECT_FALSE(ai_after->unhealthy);
  EXPECT_EQ(ai_after->outstanding, 0u);
  EXPECT_TRUE(pool.slot_quarantined(0));
  EXPECT_TRUE(pool.begin_frame(1, meta(12), "ai", 900'000'000LL).valid());
}

TEST(FramePool, WatchdogQuarantinesEachSlotOfALeakedConsumer)
{
  FramePool pool(3, "capture");
  std::vector<FrameLease> leaked;
  for (uint32_t i = 0; i < 3; ++i) {
    FrameLease lease = pool.begin_frame(i, meta(i + 1), "capture", 0);
    leaked.push_back(lease.retain("encode", 0));
  }
  pool.poll_watchdog(600'000'000LL);
  EXPECT_EQ(pool.stats().overdue_leases, 3u);
  EXPECT_EQ(pool.stats().slots_quarantined, 3u);
  EXPECT_EQ(pool.free_slots(), 0u);
  leaked.clear();
  // Three capture holds were released immediately after each retain; the
  // three leaked holds release now.
  EXPECT_EQ(pool.stats().leases_released, 6u);
  EXPECT_EQ(pool.stats().slots_quarantined, 3u);
}

TEST(FramePool, BeginBusyNeverStealsALeasedSlot)
{
  FramePool pool(1, "capture");
  FrameLease lease = pool.begin_frame(0, meta(1), "capture", 0);
  ASSERT_TRUE(lease.valid());
  FrameLease second = pool.begin_frame(0, meta(2), "capture", 0);
  EXPECT_FALSE(second.valid());
  EXPECT_EQ(pool.stats().begin_busy, 1u);
  EXPECT_EQ(lease.meta().frame_id, 1u);
}

TEST(FramePool, LongRunOfReleasedFramesDoesNotLeak)
{
  FramePool pool(4, "capture");
  for (uint32_t i = 0; i < 4; ++i) {
    pool.set_slot_driver_owned(i, true);
  }
  pool.set_release_callback([&](uint32_t slot) {EXPECT_TRUE(pool.mark_driver_owned(slot));});
  int64_t now = 0;
  uint64_t frames = 0;
  // 10 minutes at 30 fps: 18,000 frames, each with capture, encode and AI
  // holds released.
  for (int i = 0; i < 18'000; ++i) {
    now += 33'333'333LL;
    const uint32_t slot = static_cast<uint32_t>(i % 4);
    ASSERT_TRUE(pool.take_from_driver(slot));
    FrameLease capture = pool.begin_frame(slot, meta(++frames), "capture", now);
    ASSERT_TRUE(capture.valid());
    FrameLease encode = capture.retain("encode", now);
    FrameLease ai = capture.retain("ai", now);
    ASSERT_TRUE(encode.valid());
    ASSERT_TRUE(ai.valid());
    capture = FrameLease();
    encode = FrameLease();
    ai = FrameLease();
    pool.poll_watchdog(now);
  }
  const FramePoolStats stats = pool.stats();
  EXPECT_EQ(stats.frames_started, 18'000u);
  EXPECT_EQ(stats.leases_created, 54'000u);
  EXPECT_EQ(stats.leases_released, 54'000u);
  EXPECT_EQ(stats.overdue_leases, 0u);
  EXPECT_EQ(stats.slots_quarantined, 0u);
  EXPECT_EQ(stats.slots_driver_owned, 4u);
  EXPECT_EQ(stats.slots_leased, 0u);
}
