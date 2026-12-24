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
#include <vector>

#include "robot_webrtc/av/encode/encoded_frame_queue.hpp"

namespace
{
using robot_webrtc::av::EncodedFrameQueue;
using robot_webrtc::av::EncodedQueuePushResult;
using robot_webrtc::av::VideoAccessUnit;
using robot_webrtc::av::VideoAccessUnitPtr;

VideoAccessUnitPtr makeUnit(bool key, size_t bytes, uint64_t frame_id = 1)
{
  auto unit = std::make_shared<VideoAccessUnit>();
  unit->keyframe = key;
  unit->frame_id = frame_id;
  unit->data.assign(bytes, 0x42);
  return unit;
}

TEST(EncodedFrameQueue, AcceptsUntilBudgetAndDropsOldestNonKeyframe)
{
  EncodedFrameQueue queue(3500);
  EncodedQueuePushResult result;
  auto key = makeUnit(true, 2000, 1);
  auto p1 = makeUnit(false, 1000, 2);
  auto p2 = makeUnit(false, 1000, 3);

  EXPECT_TRUE(queue.push(key, &result));
  EXPECT_TRUE(result.accepted);
  EXPECT_FALSE(result.keyframe_needed);
  EXPECT_TRUE(queue.push(p1, &result));
  EXPECT_FALSE(result.keyframe_needed);
  EXPECT_EQ(queue.sizeBytes(), 3000u);

  // Overflow: drop the oldest non-keyframe (p1), keep the keyframe and p2,
  // and ask the caller for an IDR.
  EXPECT_TRUE(queue.push(p2, &result));
  EXPECT_TRUE(result.accepted);
  EXPECT_TRUE(result.keyframe_needed);
  EXPECT_EQ(result.dropped_non_keyframes, 1u);
  EXPECT_EQ(queue.sizeFrames(), 2u);
  EXPECT_EQ(queue.sizeBytes(), 3000u);

  const auto st = queue.stats();
  EXPECT_EQ(st.pushed, 3u);
  EXPECT_EQ(st.dropped_non_keyframes, 1u);
  EXPECT_EQ(st.keyframe_requests, 1u);
  EXPECT_EQ(st.max_depth_frames, 2u);
  EXPECT_EQ(st.max_depth_bytes, 3000u);

  auto first = queue.pop();
  ASSERT_TRUE(first);
  EXPECT_EQ(first->frame_id, 1u);
  EXPECT_TRUE(first->keyframe);
  auto second = queue.pop();
  ASSERT_TRUE(second);
  EXPECT_EQ(second->frame_id, 3u);
  EXPECT_FALSE(second->keyframe);
  EXPECT_FALSE(queue.pop());
}

TEST(EncodedFrameQueue, IncomingKeyframeReplacesOldKeyframeWithoutRequestingIdr)
{
  EncodedFrameQueue queue(1500);
  EncodedQueuePushResult result;
  EXPECT_TRUE(queue.push(makeUnit(true, 1000, 1), &result));
  EXPECT_TRUE(queue.push(makeUnit(true, 1000, 2), &result));
  EXPECT_TRUE(result.accepted);
  // The new keyframe supersedes the old one and is itself the IDR.
  EXPECT_FALSE(result.keyframe_needed);
  EXPECT_EQ(result.dropped_keyframes, 1u);
  EXPECT_EQ(queue.sizeFrames(), 1u);
  auto unit = queue.pop();
  ASSERT_TRUE(unit);
  EXPECT_EQ(unit->frame_id, 2u);
  EXPECT_TRUE(unit->keyframe);
}

TEST(EncodedFrameQueue, DropsIncomingNonKeyWhenOnlyKeyframesRemain)
{
  EncodedFrameQueue queue(1500);
  EncodedQueuePushResult result;
  EXPECT_TRUE(queue.push(makeUnit(true, 1000, 1), &result));
  EXPECT_FALSE(result.keyframe_needed);
  EXPECT_FALSE(queue.push(makeUnit(false, 1000, 2), &result));
  EXPECT_FALSE(result.accepted);
  EXPECT_TRUE(result.keyframe_needed);
  EXPECT_TRUE(result.dropped_incoming);
  EXPECT_EQ(queue.sizeFrames(), 1u);
  EXPECT_EQ(queue.stats().dropped_incoming, 1u);
  EXPECT_EQ(queue.stats().keyframe_requests, 1u);
}

TEST(EncodedFrameQueue, RejectsFrameLargerThanBudget)
{
  EncodedFrameQueue queue(500);
  EncodedQueuePushResult result;
  EXPECT_FALSE(queue.push(makeUnit(true, 1000, 1), &result));
  EXPECT_FALSE(result.accepted);
  EXPECT_TRUE(result.keyframe_needed);
  EXPECT_TRUE(result.dropped_incoming);
  EXPECT_EQ(queue.sizeFrames(), 0u);
  EXPECT_FALSE(queue.push(nullptr, &result));
}

TEST(EncodedFrameQueue, ClearAndEmptyAreBounded)
{
  EncodedFrameQueue queue(4096);
  queue.push(makeUnit(true, 1000, 1));
  queue.push(makeUnit(false, 1000, 2));
  EXPECT_EQ(queue.sizeBytes(), 2000u);
  queue.clear();
  EXPECT_EQ(queue.sizeBytes(), 0u);
  EXPECT_EQ(queue.stats().queued_frames, 0u);
  EXPECT_FALSE(queue.pop());
}
}  // namespace
