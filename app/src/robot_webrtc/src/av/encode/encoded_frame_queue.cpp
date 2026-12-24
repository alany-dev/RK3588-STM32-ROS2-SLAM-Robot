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
#include "robot_webrtc/av/encode/encoded_frame_queue.hpp"

#include <algorithm>
#include <utility>

namespace robot_webrtc::av
{
EncodedFrameQueue::EncodedFrameQueue(size_t max_queue_bytes)
: max_queue_bytes_(max_queue_bytes == 0 ? 1 : max_queue_bytes)
{
  stats_.max_queue_bytes = max_queue_bytes_;
}

bool EncodedFrameQueue::push(
  const VideoAccessUnitPtr & unit, EncodedQueuePushResult * result)
{
  EncodedQueuePushResult outcome;
  if (!unit || unit->data.empty()) {
    if (result) {
      *result = outcome;
    }
    return false;
  }
  const size_t unit_bytes = unit->data.size();

  std::lock_guard<std::mutex> lock(mutex_);
  stats_.queued_frames = frames_.size();
  stats_.queued_bytes = bytes_;

  // A single frame larger than the whole budget can never be sent.
  if (unit_bytes > max_queue_bytes_) {
    stats_.overflow_events++;
    stats_.dropped_incoming++;
    stats_.keyframe_requests++;
    outcome.keyframe_needed = true;
    outcome.dropped_incoming = true;
    if (result) {
      *result = outcome;
    }
    return false;
  }

  bool any_drop = false;
  while (bytes_ + unit_bytes > max_queue_bytes_) {
    auto oldest_non_key = std::find_if(
      frames_.begin(), frames_.end(),
      [](const VideoAccessUnitPtr & frame) {return !frame->keyframe;});
    if (oldest_non_key == frames_.end()) {
      break;
    }
    bytes_ -= (*oldest_non_key)->data.size();
    frames_.erase(oldest_non_key);
    stats_.dropped_non_keyframes++;
    outcome.dropped_non_keyframes++;
    any_drop = true;
  }

  if (bytes_ + unit_bytes > max_queue_bytes_) {
    if (!unit->keyframe) {
      // Only keyframes are queued; keep them so the decoder can still start.
      // The incoming non-key frame is the one that has to go.
      stats_.dropped_incoming++;
      outcome.dropped_incoming = true;
      outcome.keyframe_needed = true;
      if (any_drop || outcome.dropped_incoming) {
        stats_.overflow_events++;
      }
      stats_.keyframe_requests++;
      if (result) {
        *result = outcome;
      }
      return false;
    }
    // The incoming keyframe supersedes older queued keyframes; drop the
    // oldest ones until it fits.
    while (!frames_.empty() && bytes_ + unit_bytes > max_queue_bytes_) {
      bytes_ -= frames_.front()->data.size();
      frames_.pop_front();
      stats_.dropped_keyframes++;
      outcome.dropped_keyframes++;
      any_drop = true;
    }
  }

  if (any_drop) {
    stats_.overflow_events++;
  }
  frames_.push_back(unit);
  bytes_ += unit_bytes;
  stats_.pushed++;
  outcome.accepted = true;
  // A new keyframe itself resynchronizes the decoder, so only a gap in front
  // of non-key output needs an IDR request.
  outcome.keyframe_needed = any_drop && !unit->keyframe;
  if (outcome.keyframe_needed) {
    stats_.keyframe_requests++;
  }
  stats_.queued_frames = frames_.size();
  stats_.queued_bytes = bytes_;
  stats_.max_depth_frames = std::max<uint64_t>(
    stats_.max_depth_frames, frames_.size());
  stats_.max_depth_bytes = std::max<uint64_t>(stats_.max_depth_bytes, bytes_);
  if (result) {
    *result = outcome;
  }
  return true;
}

VideoAccessUnitPtr EncodedFrameQueue::pop()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (frames_.empty()) {
    return nullptr;
  }
  VideoAccessUnitPtr unit = std::move(frames_.front());
  frames_.pop_front();
  bytes_ -= unit->data.size();
  stats_.popped++;
  stats_.queued_frames = frames_.size();
  stats_.queued_bytes = bytes_;
  return unit;
}

void EncodedFrameQueue::clear()
{
  std::lock_guard<std::mutex> lock(mutex_);
  frames_.clear();
  bytes_ = 0;
  stats_.queued_frames = 0;
  stats_.queued_bytes = 0;
}

size_t EncodedFrameQueue::sizeFrames() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return frames_.size();
}

size_t EncodedFrameQueue::sizeBytes() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return bytes_;
}

size_t EncodedFrameQueue::maxQueueBytes() const
{
  return max_queue_bytes_;
}

EncodedQueueStats EncodedFrameQueue::stats() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  EncodedQueueStats copy = stats_;
  copy.queued_frames = frames_.size();
  copy.queued_bytes = bytes_;
  copy.max_queue_bytes = max_queue_bytes_;
  return copy;
}
}  // namespace robot_webrtc::av
