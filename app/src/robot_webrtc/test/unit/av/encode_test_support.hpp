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

#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "robot_webrtc/av/encode/video_encoder.hpp"
#include "robot_webrtc/av/frame/frame_meta.hpp"
#include "robot_webrtc/av/frame/frame_pool.hpp"

namespace robot_webrtc::av::test
{
inline bool waitUntil(
  const std::function<bool()> & predicate, int timeout_ms = 4000)
{
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return predicate();
}

// Small host-backed frame pool (64x48 NV12) for stage tests.
class TestFrameSource
{
public:
  static constexpr uint32_t kWidth = 64;
  static constexpr uint32_t kHeight = 48;
  static constexpr uint32_t kStride = 64;
  static constexpr uint32_t kAlignedHeight = 48;
  static constexpr size_t kUvOffset =
    static_cast<size_t>(kStride) * kAlignedHeight;
  static constexpr size_t kBytes = kUvOffset * 3 / 2;

  explicit TestFrameSource(size_t capacity = 8)
  : pool_(capacity, "test", 500'000'000)
  {
    buffers_.resize(capacity);
    for (size_t i = 0; i < capacity; ++i) {
      buffers_[i].assign(kBytes, 0);
      pool_.set_buffer(
        static_cast<uint32_t>(i), -1, buffers_[i].data(), buffers_[i].size());
    }
  }

  FrameLease acquire(int64_t now_ns)
  {
    CaptureMetaParams params;
    params.frame_id = next_frame_id_++;
    params.sequence = next_frame_id_;
    params.capture_ts_mono_ns = now_ns;
    params.width = kWidth;
    params.height = kHeight;
    params.stride = kStride;
    params.aligned_height = kAlignedHeight;
    params.buffer_bytes = kBytes;
    params.uv_offset = kUvOffset;
    params.ros_frame_id = "test_frame";
    params.camera_model = "test_camera";
    params.calibration_version = "test";
    FrameMeta meta = make_capture_meta(params);
    return pool_.acquire(meta, "test", now_ns, FramePriority::kHigh);
  }

  FramePool & pool() {return pool_;}

private:
  FramePool pool_;
  std::vector<std::vector<uint8_t>> buffers_;
  uint64_t next_frame_id_ = 1;
};

class FakeVideoEncoder : public VideoEncoder
{
public:
  const char * name() const override {return "fake";}

  bool open(const VideoEncoderConfig & config, std::string & error) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    open_calls_++;
    if (fail_open_) {
      error = "fake open failure";
      return false;
    }
    config_ = config;
    opened_ = true;
    return true;
  }

  bool reconfigure(
    const VideoEncoderConfig & config, std::string & error) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    (void)error;
    reconfigures_++;
    config_ = config;
    keyframe_requested_ = true;
    return true;
  }

  bool putFrame(const FrameLease & lease, std::string & error) override
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!opened_) {
      error = "fake encoder closed";
      return false;
    }
    if (fail_put_) {
      error = "fake put failure";
      return false;
    }
    if (block_put_) {
      put_entered_++;
      cv_.notify_all();
      cv_.wait(lock, [this]() {return !block_put_ || !opened_;});
      if (!opened_) {
        error = "fake encoder closed";
        return false;
      }
    }
    if (max_in_flight_ > 0 && pending_.size() >= max_in_flight_) {
      error = "fake encoder full";
      return false;
    }
    PendingFrame frame;
    frame.lease = lease;
    const FrameMeta & meta = lease.meta();
    frame.unit.frame_id = meta.frame_id;
    frame.unit.sequence = meta.sequence;
    frame.unit.capture_ts_mono_ns = meta.capture_ts_mono_ns;
    frame.unit.ros_stamp_ns = meta.ros_stamp_ns;
    frame.unit.width = meta.width;
    frame.unit.height = meta.height;
    const uint64_t gop = config_.resolved_gop_frames() > 0 ?
      static_cast<uint64_t>(config_.resolved_gop_frames()) : 1;
    const bool key = keyframe_requested_ || (next_index_ % gop == 0);
    next_index_++;
    keyframe_requested_ = false;
    frame.unit.keyframe = key;
    frame.unit.data.assign(key ? key_bytes_ : non_key_bytes_, 0x42);
    pending_.push_back(std::move(frame));
    stats_.frames_submitted++;
    stats_.in_flight = pending_.size();
    return true;
  }

  bool pollAccessUnit(VideoAccessUnit & out) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!opened_ || hold_outputs_ || pending_.empty()) {
      return false;
    }
    PendingFrame frame = std::move(pending_.front());
    pending_.pop_front();
    out = std::move(frame.unit);
    stats_.frames_encoded++;
    stats_.bytes_out += out.data.size();
    if (out.keyframe) {
      stats_.keyframes++;
    }
    stats_.in_flight = pending_.size();
    return true;
  }

  void requestKeyframe() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    keyframe_requested_ = true;
    stats_.keyframe_requests++;
  }

  void close() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    opened_ = false;
    pending_.clear();
    stats_.in_flight = 0;
    cv_.notify_all();
  }

  bool is_open() const override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return opened_;
  }

  uint32_t width() const override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<uint32_t>(config_.width);
  }

  uint32_t height() const override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<uint32_t>(config_.height);
  }

  VideoEncoderStats stats() const override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    VideoEncoderStats copy = stats_;
    copy.in_flight = pending_.size();
    return copy;
  }

  void setFailOpen(bool value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    fail_open_ = value;
  }

  void setFailPut(bool value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    fail_put_ = value;
  }

  void setHoldOutputs(bool value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    hold_outputs_ = value;
    cv_.notify_all();
  }

  void setBlockPut(bool value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    block_put_ = value;
    cv_.notify_all();
  }

  void setMaxInFlight(size_t value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    max_in_flight_ = value;
  }

  void setFrameSizes(size_t key_bytes, size_t non_key_bytes)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    key_bytes_ = key_bytes;
    non_key_bytes_ = non_key_bytes;
  }

  int putEntered() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return put_entered_;
  }

  VideoEncoderConfig config() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_;
  }

  int reconfigures() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return reconfigures_;
  }

  void resetFrameIndex()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    next_index_ = 0;
  }

private:
  struct PendingFrame
  {
    FrameLease lease;
    VideoAccessUnit unit;
  };

  mutable std::mutex mutex_;
  std::condition_variable cv_;
  VideoEncoderConfig config_;
  bool opened_ = false;
  bool fail_open_ = false;
  bool fail_put_ = false;
  bool hold_outputs_ = false;
  bool block_put_ = false;
  int put_entered_ = 0;
  size_t max_in_flight_ = 0;
  size_t key_bytes_ = 2000;
  size_t non_key_bytes_ = 1000;
  uint64_t next_index_ = 0;
  int open_calls_ = 0;
  int reconfigures_ = 0;
  bool keyframe_requested_ = false;
  std::deque<PendingFrame> pending_;
  VideoEncoderStats stats_;
};
}  // namespace robot_webrtc::av::test
