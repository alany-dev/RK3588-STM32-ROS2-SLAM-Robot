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

#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "encode_test_support.hpp"
#include "robot_webrtc/av/perception/frame_ring.hpp"

namespace
{
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::SharedFrame;
using robot_webrtc::av::SharedFrameRing;
using robot_webrtc::av::test::TestFrameSource;

const int64_t kNow = 5'000'000'000LL;

TEST(SharedFrameRing, CopiesBytesAndMetadata)
{
  TestFrameSource source(4);
  FrameLease lease = source.acquire(kNow);
  ASSERT_TRUE(lease.valid());
  std::memset(lease.data(), 0x5a, lease.meta().buffer_bytes);
  SharedFrameRing ring(2);
  std::string error;
  auto frame = ring.copy_from(lease, error);
  ASSERT_TRUE(frame != nullptr) << error;
  EXPECT_EQ(frame->meta.frame_id, lease.meta().frame_id);
  EXPECT_EQ(frame->meta.capture_ts_mono_ns, static_cast<int64_t>(kNow));
  EXPECT_EQ(frame->meta.width, TestFrameSource::kWidth);
  EXPECT_EQ(frame->meta.height, TestFrameSource::kHeight);
  ASSERT_EQ(frame->nv12.size(), lease.meta().buffer_bytes);
  EXPECT_EQ(frame->nv12[0], 0x5a);
  EXPECT_EQ(frame->nv12.back(), 0x5a);
  EXPECT_EQ(ring.in_use(), 1u);
  EXPECT_EQ(ring.acquired(), 1u);
  EXPECT_EQ(ring.released(), 0u);
  frame.reset();
  EXPECT_EQ(ring.in_use(), 0u);
  EXPECT_EQ(ring.released(), 1u);
}

TEST(SharedFrameRing, FullRingDropsNewestWithoutWaiting)
{
  TestFrameSource source(4);
  SharedFrameRing ring(2);
  std::string error;
  auto first = ring.copy_from(source.acquire(kNow), error);
  auto second = ring.copy_from(source.acquire(kNow + 1), error);
  ASSERT_TRUE(first != nullptr);
  ASSERT_TRUE(second != nullptr);
  error.clear();
  auto third = ring.copy_from(source.acquire(kNow + 2), error);
  EXPECT_EQ(third, nullptr);
  EXPECT_FALSE(error.empty());
  EXPECT_EQ(ring.rejected_full(), 1u);
  EXPECT_EQ(ring.in_use(), 2u);
  // The earlier frames are untouched: a full ring drops the newest candidate.
  EXPECT_EQ(first->meta.frame_id, 1u);
  EXPECT_EQ(second->meta.frame_id, 2u);
  first.reset();
  EXPECT_EQ(ring.in_use(), 1u);
  auto fourth = ring.copy_from(source.acquire(kNow + 3), error);
  ASSERT_TRUE(fourth != nullptr) << error;
  EXPECT_EQ(fourth->meta.frame_id, 4u);
}

TEST(SharedFrameRing, CopyDoesNotRetainThePoolLease)
{
  TestFrameSource source(2);
  SharedFrameRing ring(2);
  std::string error;
  std::shared_ptr<const SharedFrame> frame;
  {
    FrameLease lease = source.acquire(kNow);
    frame = ring.copy_from(lease, error);
    ASSERT_TRUE(frame != nullptr) << error;
    EXPECT_EQ(source.pool().stats().slots_leased, 1u);
  }
  // The frame copy outlives the pool lease; the pool slot is already free.
  EXPECT_EQ(source.pool().stats().slots_leased, 0u);
  EXPECT_EQ(source.pool().stats().leases_released, 1u);
  EXPECT_EQ(ring.in_use(), 1u);
  EXPECT_EQ(frame->meta.frame_id, 1u);
}

TEST(SharedFrameRing, InvalidLeaseIsRejected)
{
  SharedFrameRing ring(1);
  std::string error;
  FrameLease empty;
  EXPECT_EQ(ring.copy_from(empty, error), nullptr);
  EXPECT_FALSE(error.empty());
  EXPECT_EQ(ring.in_use(), 0u);
  EXPECT_EQ(ring.capacity(), 1u);
}
}  // namespace
