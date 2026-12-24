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
#include <memory>
#include <mutex>

#include "robot_webrtc/av/encode/video_encoder.hpp"

namespace robot_webrtc::av
{
using VideoAccessUnitPtr = std::shared_ptr<const VideoAccessUnit>;

struct EncodedQueuePushResult
{
  bool accepted = false;
  // The caller must request an IDR because a gap was introduced in front of
  // non-key frames (or because the incoming non-key frame was dropped).
  bool keyframe_needed = false;
  uint32_t dropped_non_keyframes = 0;
  uint32_t dropped_keyframes = 0;
  bool dropped_incoming = false;
};

struct EncodedQueueStats
{
  uint64_t pushed = 0;
  uint64_t popped = 0;
  uint64_t dropped_non_keyframes = 0;
  uint64_t dropped_keyframes = 0;
  uint64_t dropped_incoming = 0;
  uint64_t overflow_events = 0;
  uint64_t keyframe_requests = 0;
  uint64_t queued_frames = 0;
  uint64_t queued_bytes = 0;
  uint64_t max_depth_frames = 0;
  uint64_t max_depth_bytes = 0;
  uint64_t max_queue_bytes = 0;
};

// Bounded, non-blocking send queue for one viewer/destination.
//
// Push never blocks.  When the byte budget is exceeded it evicts the oldest
// non-keyframe first and reports keyframe_needed so the caller can request an
// IDR.  Keyframes are kept because a decoder needs them to resynchronize; if
// the queue holds only keyframes, a newly pushed keyframe replaces the oldest
// keyframe, while a new non-keyframe is dropped (with keyframe_needed set).
// Every mutation is thread-safe so the encoder thread can push while a sender
// thread pops.
class EncodedFrameQueue
{
public:
  explicit EncodedFrameQueue(size_t max_queue_bytes);

  bool push(const VideoAccessUnitPtr & unit, EncodedQueuePushResult * result = nullptr);
  VideoAccessUnitPtr pop();
  void clear();

  size_t sizeFrames() const;
  size_t sizeBytes() const;
  size_t maxQueueBytes() const;
  EncodedQueueStats stats() const;

private:
  mutable std::mutex mutex_;
  std::deque<VideoAccessUnitPtr> frames_;
  size_t bytes_ = 0;
  size_t max_queue_bytes_ = 1;
  EncodedQueueStats stats_;
};
}  // namespace robot_webrtc::av
