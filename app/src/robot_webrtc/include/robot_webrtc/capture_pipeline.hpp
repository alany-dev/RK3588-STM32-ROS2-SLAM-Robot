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

#include "robot_webrtc/clock_offset.hpp"
#include "robot_webrtc/frame_meta.hpp"
#include "robot_webrtc/frame_pool.hpp"
#include "robot_webrtc/image_convert.hpp"

namespace robot_webrtc
{
// One buffer dequeued from the capture device.
struct CapturedBuffer
{
  uint32_t slot = 0;
  uint32_t sequence = 0;
  // Driver-supplied frame start (SOF) timestamp on CLOCK_MONOTONIC.
  int64_t capture_ts_mono_ns = 0;
};

struct CaptureDeviceConfig
{
  uint32_t width = 1920;
  uint32_t height = 1080;
  uint32_t buffers = 4;
  uint32_t max_fps = 30;
  std::string video_device = "/dev/video11";
  std::string dma_heap = "/dev/dma_heap/cma";
  std::string ros_frame_id = "mix415_optical_frame";
  std::string camera_model = "imx415_cam0";
  std::string calibration_version;
};

struct CaptureGeometry
{
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t stride = 0;
  uint32_t aligned_height = 0;
  size_t buffer_bytes = 0;
  size_t uv_offset = 0;
};

// Device-facing seam for the capture loop: a V4L2 DMABUF device in
// production, a scripted fake in host tests.
class CaptureDevice
{
public:
  virtual ~CaptureDevice() = default;

  // Negotiate the format, allocate and queue the buffers and start streaming.
  virtual bool start(const CaptureDeviceConfig & config, std::string & error) = 0;
  virtual void stop() = 0;

  virtual CaptureGeometry geometry() const = 0;
  // dmabuf fd and CPU-mapped pointer of one buffer slot.
  virtual bool buffer(
    uint32_t slot, int & dmabuf_fd, void * & data, size_t & capacity) const = 0;

  // Next completed buffer; false when none is ready within timeout_ms.
  virtual bool dequeue(CapturedBuffer & buffer, int timeout_ms) = 0;
  // Give a slot back to the driver once all consumers released it.
  virtual bool requeue(uint32_t slot) = 0;
};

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
}  // namespace robot_webrtc
