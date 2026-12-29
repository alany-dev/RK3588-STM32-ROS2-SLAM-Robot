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
#include "robot_webrtc/av/capture/capture_pipeline.hpp"

#include <algorithm>
#include <utility>

namespace robot_webrtc::av
{
namespace
{
int64_t period_from_fps(uint32_t max_fps)
{
  if (max_fps == 0) {
    return 0;
  }
  return 1'000'000'000LL / static_cast<int64_t>(max_fps);
}
}  // namespace

CapturePipeline::CapturePipeline(
  CaptureDevice & device, FramePool & pool, ClockOffsetEstimator & clock,
  CaptureDeviceConfig config, NowFn monotonic_now)
: device_(device),
  pool_(pool),
  clock_(clock),
  config_(std::move(config)),
  monotonic_now_(std::move(monotonic_now)),
  pacer_(period_from_fps(config_.max_fps), 2'000'000)
{
}

CapturePipeline::~CapturePipeline()
{
  stop();
}

bool CapturePipeline::start(std::string & error)
{
  if (running_.load()) {
    error = "capture pipeline already running";
    return false;
  }
  if (!device_.start(config_, error)) {
    return false;
  }
  geometry_ = device_.geometry();
  if (geometry_.width == 0 || geometry_.height == 0 || geometry_.stride < geometry_.width) {
    error = "capture device reported invalid geometry";
    device_.stop();
    return false;
  }
  const size_t capacity = std::min<size_t>(pool_.capacity(), config_.buffers);
  if (capacity == 0) {
    error = "capture pool has no slots";
    device_.stop();
    return false;
  }
  for (size_t i = 0; i < capacity; ++i) {
    const uint32_t slot = static_cast<uint32_t>(i);
    int fd = -1;
    void * data = nullptr;
    size_t cap = 0;
    if (!device_.buffer(slot, fd, data, cap)) {
      error = "capture device has no buffer for slot " + std::to_string(slot);
      device_.stop();
      return false;
    }
    pool_.set_buffer(slot, fd, data, cap);
    pool_.set_slot_driver_owned(slot, true);
  }
  // Keep one buffer for high-priority consumers (encode) when the pool is
  // under pressure, so a slow low-priority consumer cannot starve capture.
  pool_.set_high_priority_reserve(1);
  pool_.set_release_callback([this](uint32_t slot) {recycle_slot(slot);});
  pacer_.reset();
  next_frame_id_ = 1;
  accepted_since_refresh_ = 0;
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.last_frame_mono_ns = monotonic_now_();
  }
  running_.store(true);
  return true;
}

bool CapturePipeline::restart_with_config(
  const CaptureDeviceConfig & config, std::string & error)
{
  stop();
  config_ = config;
  return start(error);
}

void CapturePipeline::stop()
{
  if (!running_.exchange(false)) {
    return;
  }
  pool_.set_release_callback(nullptr);
  device_.stop();
  // Reset pool slot ownership so a restart (for example after switching V4L2
  // DMABUF -> MMAP copy) can re-register every slot as driver-owned.
  for (size_t i = 0; i < pool_.capacity(); ++i) {
    const uint32_t slot = static_cast<uint32_t>(i);
    if (pool_.slot_driver_owned(slot)) {
      pool_.set_slot_driver_owned(slot, false);
    }
  }
}

void CapturePipeline::add_consumer(
  const std::string & name, FrameConsumer consumer, FramePriority priority)
{
  consumers_.push_back(ConsumerEntry{name, std::move(consumer), priority});
}

bool CapturePipeline::admit(FramePriority priority, const FramePoolStats & pool_stats) const
{
  // Always keep one buffer queued in the driver so capture never stalls on a
  // consumer.  Of the remaining buffers, the last high_priority_reserve ones
  // are kept for high-priority consumers (encoding); low-priority consumers
  // (AI, debug) are refused first.
  if (pool_stats.slots_driver_owned == 0) {
    return false;
  }
  const size_t available = pool_stats.slots_driver_owned - 1;
  if (available == 0) {
    return false;
  }
  if (priority == FramePriority::kLow && available <= pool_.high_priority_reserve()) {
    return false;
  }
  return true;
}

void CapturePipeline::recycle_slot(uint32_t slot)
{
  // Called when the last hold on a slot is released (slot is Releasing).
  // Return it to the driver immediately so capture cannot be starved by
  // consumers; quarantine the slot if the driver refuses the requeue.
  if (!requeue_slot(slot)) {
    pool_.quarantine_slot(slot);
    requeue_failures_.fetch_add(1);
    return;
  }
  recycled_slots_.fetch_add(1);
}

bool CapturePipeline::requeue_slot(uint32_t slot)
{
  if (!device_.requeue(slot)) {
    return false;
  }
  if (!pool_.mark_driver_owned(slot)) {
    return false;
  }
  return true;
}

bool CapturePipeline::poll(int timeout_ms)
{
  CapturedBuffer buffer;
  if (!device_.dequeue(buffer, timeout_ms)) {
    return false;
  }
  const int64_t now = monotonic_now_();
  process(buffer, now);
  return true;
}

CapturePipeline::StepResult CapturePipeline::process(CapturedBuffer & buffer, int64_t now_ns)
{
  StepResult result;
  std::unique_lock<std::mutex> stats_lock(stats_mutex_);
  stats_.dequeued++;
  result.frame_id = next_frame_id_;

  if (buffer.slot >= pool_.capacity()) {
    result.metadata_invalid = true;
    stats_.metadata_invalid++;
    return result;
  }
  if (pool_.slot_quarantined(buffer.slot)) {
    result.quarantined_slot = true;
    stats_.quarantined_drops++;
    return result;
  }
  if (!pool_.take_from_driver(buffer.slot)) {
    result.busy_slot = true;
    stats_.busy_slot_drops++;
    pool_.quarantine_slot(buffer.slot);
    return result;
  }

  if (!pacer_.accept(now_ns)) {
    result.paced_drop = true;
    stats_.paced_dropped++;
    requeue_slot(buffer.slot);
    return result;
  }

  CaptureMetaParams params;
  params.frame_id = next_frame_id_;
  params.sequence = buffer.sequence;
  params.capture_ts_mono_ns = buffer.capture_ts_mono_ns;
  params.clock_offset_ns = clock_.offset_ns();
  params.width = geometry_.width;
  params.height = geometry_.height;
  params.stride = geometry_.stride;
  params.aligned_height = geometry_.aligned_height;
  params.buffer_bytes = geometry_.buffer_bytes;
  params.uv_offset = geometry_.uv_offset;
  params.ros_frame_id = config_.ros_frame_id;
  params.camera_model = config_.camera_model;
  params.calibration_version = config_.calibration_version;
  FrameMeta meta = make_capture_meta(params);
  if (!frame_meta_consistent(meta)) {
    result.metadata_invalid = true;
    stats_.metadata_invalid++;
    requeue_slot(buffer.slot);
    return result;
  }

  FrameLease lease = pool_.begin_frame(buffer.slot, meta, "capture", now_ns);
  if (!lease.valid()) {
    result.busy_slot = true;
    stats_.busy_slot_drops++;
    pool_.quarantine_slot(buffer.slot);
    return result;
  }

  result.accepted = true;
  result.meta = meta;
  last_meta_ = meta;
  stats_.accepted++;
  stats_.last_frame_mono_ns = now_ns;
  accepted_since_refresh_++;
  next_frame_id_++;

  for (const auto & consumer : consumers_) {
    const FramePoolStats pool_stats = pool_.stats();
    if (!admit(consumer.priority, pool_stats)) {
      if (consumer.priority == FramePriority::kHigh) {
        stats_.high_priority_dropped++;
      } else {
        stats_.low_priority_dropped++;
      }
      continue;
    }
    FrameLease consumer_lease = lease.retain(consumer.name, now_ns);
    if (!consumer_lease.valid()) {
      continue;
    }
    // Consumer callbacks run without the stats lock: they may retain the
    // lease or inspect pipeline stats, but must not block capture.
    stats_lock.unlock();
    consumer.callback(consumer_lease, now_ns);
    stats_lock.lock();
  }

  // Release the capture hold; if no consumer retained the frame the pool
  // release callback requeues the slot to the driver right here.
  lease = FrameLease();

  // Refresh the realtime/monotonic offset periodically (~1/s at 30 fps).
  if (accepted_since_refresh_ >= static_cast<uint64_t>(std::max<uint32_t>(1, config_.max_fps))) {
    clock_.refresh();
    accepted_since_refresh_ = 0;
  }
  return result;
}

CapturePipelineStats CapturePipeline::stats() const
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  CapturePipelineStats copy = stats_;
  copy.recycled_slots = recycled_slots_.load();
  copy.requeue_failures = requeue_failures_.load();
  return copy;
}

FrameMeta CapturePipeline::last_meta() const
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  return last_meta_;
}

int64_t CapturePipeline::last_frame_mono_ns() const
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  return stats_.last_frame_mono_ns;
}

void CapturePipeline::poll_watchdog(int64_t now_ns)
{
  pool_.poll_watchdog(now_ns);
}
}  // namespace robot_webrtc::av
