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

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "robot_webrtc/av/capture/capture_device.hpp"
#include "robot_webrtc/av/frame/frame_meta.hpp"
#include "robot_webrtc/av/frame/frame_pool.hpp"
#include "robot_webrtc/common/time/clock.hpp"
#include "robot_webrtc/common/time/frame_pacer.hpp"

namespace robot_webrtc::av
{
using common::ClockOffsetEstimator;
using common::FramePacer;
using common::NowFn;

struct CapturePipelineStats
{
  uint64_t dequeued = 0;
  uint64_t accepted = 0;
  uint64_t paced_dropped = 0;
  uint64_t metadata_invalid = 0;
  uint64_t busy_slot_drops = 0;
  uint64_t quarantined_drops = 0;
  uint64_t recycled_slots = 0;
  uint64_t requeue_failures = 0;
  uint64_t high_priority_dropped = 0;
  uint64_t low_priority_dropped = 0;
  int64_t last_frame_mono_ns = 0;
};

// Capture loop core: dequeues frames from a CaptureDevice, paces them to
// max_fps, wraps each accepted frame in a FramePool lease, hands it to the
// registered consumers and lets the pool release callback requeue the buffer
// to the driver once the last hold is gone.
//
// Consumers must retain() a lease to keep the buffer alive and must never
// block.  Retention is admission-controlled by the number of buffers still
// queued in the driver: one buffer is always kept for capture, the next
// high_priority_reserve ones are reserved for high-priority consumers
// (encoding) and low-priority consumers (AI, debug) are refused first.
// Refused consumers are counted, and capture itself never waits for a
// consumer.
class CapturePipeline
{
public:
  struct StepResult
  {
    bool accepted = false;
    bool paced_drop = false;
    bool metadata_invalid = false;
    bool busy_slot = false;
    bool quarantined_slot = false;
    uint64_t frame_id = 0;
    FrameMeta meta;
  };

  using FrameConsumer = std::function<void (const FrameLease &, int64_t now_ns)>;

  CapturePipeline(
    CaptureDevice & device, FramePool & pool, ClockOffsetEstimator & clock,
    CaptureDeviceConfig config, NowFn monotonic_now);
  ~CapturePipeline();
  CapturePipeline(const CapturePipeline &) = delete;
  CapturePipeline & operator=(const CapturePipeline &) = delete;

  bool start(std::string & error);
  // Stop the device, replace the capture device configuration (for example
  // switching V4L2 DMABUF -> MMAP+CPU copy) and start again.  Consumers are
  // preserved; the caller must ensure old frame leases have drained.
  bool restart_with_config(
    const CaptureDeviceConfig & config, std::string & error);
  void stop();
  bool running() const {return running_.load();}

  // Dequeue one frame (waiting up to timeout_ms) and process it.
  bool poll(int timeout_ms);

  // Process one dequeued buffer; exposed for tests.
  StepResult process(CapturedBuffer & buffer, int64_t now_ns);

  void add_consumer(
    const std::string & name, FrameConsumer consumer,
    FramePriority priority = FramePriority::kHigh);
  size_t consumer_count() const {return consumers_.size();}

  CaptureGeometry geometry() const {return geometry_;}
  CapturePipelineStats stats() const;
  // Copy of the most recently accepted frame metadata.
  FrameMeta last_meta() const;
  int64_t last_frame_mono_ns() const;

  // Polls the 500 ms lease watchdog; call periodically from a supervisor.
  void poll_watchdog(int64_t now_ns);

private:
  struct ConsumerEntry
  {
    std::string name;
    FrameConsumer callback;
    FramePriority priority = FramePriority::kHigh;
  };

  void recycle_slot(uint32_t slot);
  bool requeue_slot(uint32_t slot);
  bool admit(FramePriority priority, const FramePoolStats & pool_stats) const;

  CaptureDevice & device_;
  FramePool & pool_;
  ClockOffsetEstimator & clock_;
  CaptureDeviceConfig config_;
  NowFn monotonic_now_;
  CaptureGeometry geometry_;
  FramePacer pacer_;
  std::vector<ConsumerEntry> consumers_;
  uint64_t next_frame_id_ = 1;
  uint64_t accepted_since_refresh_ = 0;
  FrameMeta last_meta_;
  mutable std::mutex stats_mutex_;
  CapturePipelineStats stats_;
  std::atomic<uint64_t> recycled_slots_{0};
  std::atomic<uint64_t> requeue_failures_{0};
  std::atomic<bool> running_{false};
};
}  // namespace robot_webrtc::av
