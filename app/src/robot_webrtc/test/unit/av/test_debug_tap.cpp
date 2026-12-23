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
#include <vector>

#include "robot_webrtc/av/image/debug_tap.hpp"
#include "robot_webrtc/av/image/image_convert.hpp"

namespace
{
using robot_webrtc::av::DebugTap;
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::FrameMeta;
using robot_webrtc::common::FramePacer;
using robot_webrtc::av::FramePool;
using robot_webrtc::av::TapOfferResult;
using robot_webrtc::av::nv12_to_rgb8;

FrameMeta make_meta(uint32_t width, uint32_t height, uint64_t frame_id)
{
  FrameMeta meta;
  meta.frame_id = frame_id;
  meta.sequence = frame_id;
  meta.width = width;
  meta.height = height;
  meta.stride = width;
  meta.aligned_height = (height + 15u) & ~15u;
  meta.uv_offset = static_cast<size_t>(width) * meta.aligned_height;
  meta.buffer_bytes = meta.uv_offset * 3 / 2;
  return meta;
}

struct TapFixture
{
  TapFixture()
  : pool(2, "capture"), tap(1920, 1080, 200'000'000LL)
  {
  }

  FramePool pool;
  DebugTap tap;
};

// Fills an NV12 frame with a solid YUV color.
void fill_nv12(
  uint8_t * data, uint32_t width, uint32_t height, uint32_t stride,
  uint32_t uv_offset, uint8_t y, uint8_t u, uint8_t v)
{
  for (uint32_t row = 0; row < height; ++row) {
    std::memset(data + row * stride, y, width);
  }
  for (uint32_t row = 0; row < height / 2; ++row) {
    uint8_t * uv = data + uv_offset + row * stride;
    for (uint32_t x = 0; x < width; x += 2) {
      uv[x] = u;
      uv[x + 1] = v;
    }
  }
}
}  // namespace

TEST(FramePacer, AcceptsFirstFrameThenEnforcesPeriodWithinTolerance)
{
  FramePacer pacer(200'000'000LL, 2'000'000LL);
  EXPECT_TRUE(pacer.accept(1'000'000'000LL));
  EXPECT_FALSE(pacer.accept(1'100'000'000LL));
  EXPECT_FALSE(pacer.accept(1'197'000'000LL));
  EXPECT_TRUE(pacer.accept(1'198'000'000LL));
  EXPECT_EQ(pacer.period_ns(), 200'000'000LL);
  pacer.reset();
  EXPECT_TRUE(pacer.accept(1'300'000'000LL));
}

TEST(ImageConvert, ConvertsBlackWhiteAndColor)
{
  const uint32_t width = 4;
  const uint32_t height = 2;
  const uint32_t stride = 4;
  const uint32_t uv_offset = stride * 2;
  std::vector<uint8_t> nv12(uv_offset * 3 / 2, 0);
  std::vector<uint8_t> rgb(width * height * 3, 0);

  // Black: Y=0, U=V=128 -> RGB 0,0,0.
  fill_nv12(nv12.data(), width, height, stride, uv_offset, 0, 128, 128);
  ASSERT_TRUE(
    nv12_to_rgb8(
      nv12.data(), width, height, stride, uv_offset, nv12.size(),
      rgb.data(), rgb.size()));
  EXPECT_EQ(rgb[0], 0);
  EXPECT_EQ(rgb[1], 0);
  EXPECT_EQ(rgb[2], 0);

  // White: Y=255, U=V=128 -> RGB 255,255,255.
  fill_nv12(nv12.data(), width, height, stride, uv_offset, 255, 128, 128);
  ASSERT_TRUE(
    nv12_to_rgb8(
      nv12.data(), width, height, stride, uv_offset, nv12.size(),
      rgb.data(), rgb.size()));
  EXPECT_EQ(rgb[0], 255);
  EXPECT_EQ(rgb[1], 255);
  EXPECT_EQ(rgb[2], 255);

  // Red (full-range BT.601): Y=76, U=85, V=255 -> ~255,0,0.
  fill_nv12(nv12.data(), width, height, stride, uv_offset, 76, 85, 255);
  ASSERT_TRUE(
    nv12_to_rgb8(
      nv12.data(), width, height, stride, uv_offset, nv12.size(),
      rgb.data(), rgb.size()));
  EXPECT_GE(rgb[0], 250);
  EXPECT_LE(rgb[1], 3);
  EXPECT_LE(rgb[2], 3);
  EXPECT_EQ(rgb[3], rgb[0]);
  EXPECT_EQ(rgb[4], rgb[1]);
}

TEST(ImageConvert, RejectsBadLayouts)
{
  std::vector<uint8_t> nv12(64, 0);
  std::vector<uint8_t> rgb(64, 0);
  EXPECT_FALSE(nv12_to_rgb8(nullptr, 2, 2, 2, 4, 12, rgb.data(), rgb.size()));
  EXPECT_FALSE(nv12_to_rgb8(nv12.data(), 0, 2, 2, 4, 12, rgb.data(), rgb.size()));
  EXPECT_FALSE(nv12_to_rgb8(nv12.data(), 3, 2, 4, 8, 12, rgb.data(), rgb.size()));
  EXPECT_FALSE(nv12_to_rgb8(nv12.data(), 2, 2, 1, 4, 12, rgb.data(), rgb.size()));
  EXPECT_FALSE(nv12_to_rgb8(nv12.data(), 2, 2, 2, 8, 8, rgb.data(), rgb.size()));
  EXPECT_FALSE(nv12_to_rgb8(nv12.data(), 2, 2, 2, 4, 12, rgb.data(), 4));
}

TEST(DebugTap, NoSubscribersMeansNoRetainNoCopy)
{
  TapFixture f;
  FrameLease capture = f.pool.begin_frame(0, make_meta(1920, 1080, 1), "capture", 0);
  ASSERT_TRUE(capture.valid());
  EXPECT_EQ(
    f.tap.offer(capture, 0, false), TapOfferResult::kNoSubscriber);
  EXPECT_EQ(f.tap.stats().offers, 1u);
  EXPECT_EQ(f.tap.stats().dropped_no_subscriber, 1u);
  EXPECT_EQ(f.tap.stats().rgb_bytes_copied, 0u);
  capture = FrameLease();
  EXPECT_TRUE(f.pool.slot_free(0));
  EXPECT_FALSE(f.tap.take().valid());
}

TEST(DebugTap, RateLimitsAndKeepsOnlyLatestFrame)
{
  TapFixture f;
  FrameLease first = f.pool.begin_frame(0, make_meta(1920, 1080, 1), "capture", 0);
  EXPECT_EQ(f.tap.offer(first, 1'000'000'000LL, true), TapOfferResult::kAccepted);
  EXPECT_EQ(f.tap.offer(first, 1'050'000'000LL, true), TapOfferResult::kRateLimited);
  EXPECT_EQ(f.tap.stats().dropped_rate_limited, 1u);

  FrameLease second = f.pool.begin_frame(1, make_meta(1920, 1080, 2), "capture", 0);
  EXPECT_EQ(f.tap.offer(second, 1'200'000'000LL, true), TapOfferResult::kAccepted);
  EXPECT_EQ(f.tap.stats().replaced_latest, 1u);

  // Both original capture holds can be released; the tap still owns one hold.
  first = FrameLease();
  second = FrameLease();
  EXPECT_EQ(f.pool.stats().leases_created, 2u);
  // Replacing the retained first frame released its hold.
  EXPECT_EQ(f.pool.stats().leases_released, 1u);

  FrameLease taken = f.tap.take();
  ASSERT_TRUE(taken.valid());
  EXPECT_EQ(taken.meta().frame_id, 2u);
  EXPECT_EQ(f.tap.stats().taken, 1u);
  EXPECT_FALSE(f.tap.take().valid());
  taken = FrameLease();
  EXPECT_EQ(f.pool.stats().leases_released, 2u);
  EXPECT_EQ(f.pool.free_slots(), 2u);
}

TEST(DebugTap, ConvertsNv12FrameToRgb8)
{
  TapFixture f;
  FrameMeta meta = make_meta(1920, 1080, 1);
  FrameLease lease = f.pool.begin_frame(0, meta, "capture", 0);
  ASSERT_TRUE(lease.valid());
  // The pool has no backing buffer here (data == nullptr): conversion must
  // fail cleanly rather than crash.
  std::vector<uint8_t> rgb;
  std::string error;
  EXPECT_FALSE(f.tap.convert_to_rgb8(lease, rgb, error));
  EXPECT_FALSE(error.empty());
}

TEST(DebugTap, ConvertsBackedNv12Buffer)
{
  FramePool pool(1, "capture");
  const FrameMeta meta = make_meta(4, 2, 1);
  std::vector<uint8_t> buffer(meta.buffer_bytes, 0);
  fill_nv12(buffer.data(), 4, 2, 4, static_cast<uint32_t>(meta.uv_offset), 255, 128, 128);
  pool.set_buffer(0, -1, buffer.data(), buffer.size());
  DebugTap tap(4, 2, 100'000'000LL);
  FrameLease lease = pool.begin_frame(0, meta, "capture", 0);
  ASSERT_TRUE(lease.valid());
  std::vector<uint8_t> rgb;
  std::string error;
  ASSERT_TRUE(tap.convert_to_rgb8(lease, rgb, error)) << error;
  ASSERT_EQ(rgb.size(), 24u);
  for (size_t i = 0; i < rgb.size(); ++i) {
    EXPECT_EQ(rgb[i], 255);
  }
  EXPECT_EQ(tap.stats().rgb_bytes_copied, 24u);
}
