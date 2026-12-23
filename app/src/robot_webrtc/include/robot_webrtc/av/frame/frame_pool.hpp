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
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/av/frame/frame_meta.hpp"

namespace robot_webrtc::av
{
// Admission priority.  Low-priority requests are refused first once only the
// reserved slots remain, so high-priority consumers (encoding) win over AI or
// debug work when the pool is under pressure.
enum class FramePriority
{
  kLow = 0,
  kHigh = 1,
};

struct FramePoolStats
{
  uint64_t frames_started = 0;
  uint64_t acquire_ok = 0;
  uint64_t acquire_exhausted = 0;
  uint64_t acquire_dropped_low_priority = 0;
  uint64_t begin_busy = 0;
  uint64_t leases_created = 0;
  uint64_t leases_released = 0;
  uint64_t overdue_leases = 0;
  uint64_t skipped_unhealthy = 0;
  uint64_t watchdog_polls = 0;
  uint64_t slots_free = 0;
  uint64_t slots_leased = 0;
  uint64_t slots_driver_owned = 0;
  uint64_t slots_capture_owned = 0;
  uint64_t slots_releasing = 0;
  uint64_t slots_quarantined = 0;
};

struct ConsumerHealth
{
  std::string name;
  uint64_t acquired = 0;
  uint64_t released = 0;
  uint64_t outstanding = 0;
  uint64_t overdue = 0;
  uint64_t skipped_unhealthy = 0;
  int64_t oldest_hold_ns = 0;
  int64_t last_overdue_ns = 0;
  bool unhealthy = false;
};

class FrameLease;

namespace detail
{
struct Hold;
struct PoolState;
FrameLease register_hold_locked(
  const std::shared_ptr<PoolState> & pool, uint32_t slot, uint64_t frame_id,
  const std::string & consumer, int64_t now_ns);
}  // namespace detail

// Reference-counted RAII handle to one frame buffer plus its sidecar metadata.
//
// A FrameLease may be copied freely: every copy refers to the same hold and
// does not change the reference count.  retain() creates a new, independent
// hold on the same buffer (one per consumer).  The buffer is released back to
// the pool only after the last hold (and every copy of it) is destroyed.
class FrameLease
{
public:
  FrameLease() = default;
  FrameLease(const FrameLease &) = default;
  FrameLease & operator=(const FrameLease &) = default;
  FrameLease(FrameLease &&) noexcept = default;
  FrameLease & operator=(FrameLease &&) noexcept = default;

  bool valid() const {return static_cast<bool>(hold_);}
  explicit operator bool() const {return valid();}

  uint32_t slot() const;
  const std::string & consumer() const;
  // Valid for as long as the lease is alive; immutable while the slot is leased.
  const FrameMeta & meta() const;
  int dmabuf_fd() const;
  void * data() const;
  size_t capacity() const;

  // Create a distinct hold for a consumer on the same buffer.  Returns an
  // invalid lease when the consumer is marked unhealthy, the slot is
  // quarantined or this lease is empty.
  FrameLease retain(const std::string & consumer, int64_t now_ns) const;

private:
  friend class FramePool;
  friend FrameLease detail::register_hold_locked(
    const std::shared_ptr<detail::PoolState> &, uint32_t, uint64_t,
    const std::string &, int64_t);
  explicit FrameLease(std::shared_ptr<detail::Hold> hold);
  std::shared_ptr<detail::Hold> hold_;
};

// Bounded pool of frame slots with per-consumer lease tracking, a 500 ms
// lease watchdog and explicit driver/capture ownership states.
//
// Slot life cycle for a capture pool:
//   Free -> DriverOwned (queued in V4L2) -> CaptureOwned (dequeued, being
//   processed) -> Leased (holds exist) -> Releasing (last hold gone, release
//   callback running, e.g. requeue to V4L2) -> DriverOwned.
// A slot whose hold exceeded the watchdog timeout is Quarantined forever and
// is never force-reused.  All time arguments are caller-supplied monotonic
// nanoseconds so the behaviour is deterministic in tests.
class FramePool
{
public:
  // Invoked after the last hold on a slot is released and no quarantine
  // applies.  While the callback runs the slot is in the Releasing state and
  // cannot be acquired; the callback owner must finish by either calling
  // set_slot_driver_owned(slot, true) or quarantine_slot(slot).
  using ReleaseCallback = std::function<void (uint32_t slot_index)>;
  using OverdueCallback =
    std::function<void (const std::string & consumer, uint64_t frame_id, int64_t age_ns,
      int64_t now_ns)>;

  FramePool(
    size_t capacity, std::string name = "pool",
    int64_t watchdog_timeout_ns = 500'000'000);
  ~FramePool();
  FramePool(const FramePool &) = delete;
  FramePool & operator=(const FramePool &) = delete;

  size_t capacity() const;
  const std::string & name() const;

  // Configure the backing buffer for a slot that has no holds.
  void set_buffer(uint32_t slot_index, int dmabuf_fd, void * data, size_t capacity_bytes);

  // Mark a slot as owned by a device driver (for example queued into V4L2).
  // true is valid from Free, CaptureOwned or Releasing; false is valid from
  // DriverOwned and returns the slot to the Free list.
  void set_slot_driver_owned(uint32_t slot_index, bool owned);
  bool slot_driver_owned(uint32_t slot_index) const;

  // Capture-side transitions: DriverOwned -> CaptureOwned, and
  // CaptureOwned/Releasing -> DriverOwned after the driver accepted a requeue.
  bool take_from_driver(uint32_t slot_index);
  bool mark_driver_owned(uint32_t slot_index);

  // Permanently isolate a slot that cannot be safely reused (watchdog
  // violation, requeue failure or a driver returning a slot that is still
  // leased).  Quarantined slots are never handed out again.
  void quarantine_slot(uint32_t slot_index);
  bool slot_quarantined(uint32_t slot_index) const;

  // Number of Free slots kept in reserve for high-priority acquisitions.
  void set_high_priority_reserve(size_t reserved_slots);
  size_t high_priority_reserve() const;

  // Start a frame on a specific slot (Free or CaptureOwned).  Returns invalid
  // and counts begin_busy when the slot is in a state that does not allow a
  // start; never steals or force-reuses a buffer.
  FrameLease begin_frame(
    uint32_t slot_index, const FrameMeta & meta, const std::string & consumer,
    int64_t now_ns);

  // Start a frame on the first Free slot.  Returns invalid when the pool is
  // exhausted (counted as acquire_exhausted) or when a low-priority request
  // would consume the last high-priority reserves
  // (counted as acquire_dropped_low_priority).
  FrameLease acquire(
    const FrameMeta & meta, const std::string & consumer, int64_t now_ns,
    FramePriority priority = FramePriority::kLow);

  // Flags holds older than the configured timeout, marks their consumers
  // unhealthy and quarantines their slots; no buffer is reclaimed or reused.
  // New holds for an unhealthy consumer are refused until it has released all
  // outstanding ones (clearing its unhealthy flag).
  void poll_watchdog(int64_t now_ns);

  void set_release_callback(ReleaseCallback callback);
  void set_overdue_callback(OverdueCallback callback);
  void set_watchdog_timeout_ns(int64_t timeout_ns);
  int64_t watchdog_timeout_ns() const;

  bool slot_free(uint32_t slot_index) const;
  size_t free_slots() const;
  FramePoolStats stats() const;
  std::vector<ConsumerHealth> consumer_health() const;

private:
  std::shared_ptr<detail::PoolState> state_;
};
}  // namespace robot_webrtc::av
