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
#include "robot_webrtc/av/frame/frame_pool.hpp"

#include <algorithm>
#include <map>
#include <mutex>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace robot_webrtc::av
{
namespace detail
{
enum class SlotLife : uint8_t
{
  kFree = 0,
  kDriverOwned = 1,
  kCaptureOwned = 2,
  kLeased = 3,
  kReleasing = 4,
  kQuarantined = 5,
};

struct SlotState
{
  uint32_t index = 0;
  SlotLife life = SlotLife::kFree;
  int dmabuf_fd = -1;
  void * data = nullptr;
  size_t capacity = 0;
  FrameMeta meta;
};

struct ConsumerState
{
  uint64_t acquired = 0;
  uint64_t released = 0;
  uint64_t outstanding = 0;
  uint64_t overdue = 0;
  uint64_t skipped_unhealthy = 0;
  int64_t oldest_hold_ns = 0;
  int64_t last_overdue_ns = 0;
  bool unhealthy = false;
};

struct HoldRecord
{
  uint32_t slot = 0;
  uint64_t frame_id = 0;
  std::string consumer;
  int64_t acquired_ns = 0;
  bool overdue = false;
};

struct PoolState
{
  mutable std::mutex mutex;
  std::string name;
  std::vector<SlotState> slots;
  std::map<std::string, ConsumerState> consumers;
  std::unordered_map<uint64_t, HoldRecord> holds;
  std::unordered_map<uint32_t, uint32_t> slot_hold_counts;
  uint64_t next_hold_id = 1;
  int64_t watchdog_timeout_ns = 500'000'000;
  size_t high_priority_reserve = 0;
  FramePoolStats stats;
  FramePool::ReleaseCallback release_callback;
  FramePool::OverdueCallback overdue_callback;
};

struct HoldRelease
{
  std::shared_ptr<PoolState> pool;
  uint64_t id = 0;
  uint32_t slot = 0;
  std::string consumer;

  ~HoldRelease()
  {
    if (!pool) {
      return;
    }
    FramePool::ReleaseCallback callback;
    bool last_hold = false;
    {
      std::lock_guard<std::mutex> lock(pool->mutex);
      const auto it = pool->holds.find(id);
      if (it == pool->holds.end()) {
        return;
      }
      pool->holds.erase(it);
      pool->stats.leases_released++;
      auto & cs = pool->consumers[consumer];
      cs.released++;
      if (cs.outstanding > 0) {
        cs.outstanding--;
      }
      if (cs.outstanding == 0) {
        cs.unhealthy = false;
        cs.oldest_hold_ns = 0;
      }
      auto count_it = pool->slot_hold_counts.find(slot);
      if (count_it != pool->slot_hold_counts.end()) {
        if (count_it->second > 1) {
          count_it->second--;
        } else {
          pool->slot_hold_counts.erase(count_it);
          last_hold = true;
        }
      }
      if (last_hold && slot < pool->slots.size()) {
        auto & slot_state = pool->slots[slot];
        if (slot_state.life == SlotLife::kLeased) {
          callback = pool->release_callback;
          if (callback) {
            slot_state.life = SlotLife::kReleasing;
          } else {
            slot_state.life = SlotLife::kFree;
          }
        } else if (slot_state.life != SlotLife::kQuarantined) {
          slot_state.life = SlotLife::kFree;
        }
      }
    }
    if (last_hold && callback) {
      callback(slot);
    }
  }
};

struct Hold
{
  std::shared_ptr<HoldRelease> release;
  uint32_t slot = 0;
  std::string consumer;
};
}  // namespace detail

namespace
{
const FrameMeta kEmptyMeta;

const std::string & empty_consumer()
{
  static const std::string value;
  return value;
}

bool can_start_hold(detail::SlotLife life)
{
  return life == detail::SlotLife::kFree ||
         life == detail::SlotLife::kCaptureOwned;
}

}  // namespace

namespace detail
{
// Creates a hold record and lease.  The caller must hold pool->mutex.
FrameLease register_hold_locked(
  const std::shared_ptr<PoolState> & pool, uint32_t slot,
  uint64_t frame_id, const std::string & consumer, int64_t now_ns)
{
  auto & cs = pool->consumers[consumer];
  if (cs.unhealthy) {
    pool->stats.skipped_unhealthy++;
    cs.skipped_unhealthy++;
    return FrameLease();
  }
  auto & slot_state = pool->slots[slot];
  const uint64_t id = pool->next_hold_id++;
  pool->holds.emplace(id, detail::HoldRecord{slot, frame_id, consumer, now_ns, false});
  pool->slot_hold_counts[slot]++;
  slot_state.life = detail::SlotLife::kLeased;
  pool->stats.leases_created++;
  cs.acquired++;
  cs.outstanding++;

  auto release = std::make_shared<detail::HoldRelease>();
  release->pool = pool;
  release->id = id;
  release->slot = slot;
  release->consumer = consumer;
  auto hold = std::make_shared<detail::Hold>();
  hold->release = std::move(release);
  hold->slot = slot;
  hold->consumer = consumer;
  return FrameLease(std::move(hold));
}
}  // namespace detail

FrameLease::FrameLease(std::shared_ptr<detail::Hold> hold)
: hold_(std::move(hold))
{
}

uint32_t FrameLease::slot() const
{
  return hold_ ? hold_->slot : 0;
}

const std::string & FrameLease::consumer() const
{
  return hold_ ? hold_->consumer : empty_consumer();
}

const FrameMeta & FrameLease::meta() const
{
  if (!hold_ || !hold_->release || !hold_->release->pool) {
    return kEmptyMeta;
  }
  const auto & pool = hold_->release->pool;
  if (hold_->slot >= pool->slots.size()) {
    return kEmptyMeta;
  }
  return pool->slots[hold_->slot].meta;
}

int FrameLease::dmabuf_fd() const
{
  if (!hold_ || !hold_->release || !hold_->release->pool) {
    return -1;
  }
  const auto & pool = hold_->release->pool;
  if (hold_->slot >= pool->slots.size()) {
    return -1;
  }
  return pool->slots[hold_->slot].dmabuf_fd;
}

void * FrameLease::data() const
{
  if (!hold_ || !hold_->release || !hold_->release->pool) {
    return nullptr;
  }
  const auto & pool = hold_->release->pool;
  if (hold_->slot >= pool->slots.size()) {
    return nullptr;
  }
  return pool->slots[hold_->slot].data;
}

size_t FrameLease::capacity() const
{
  if (!hold_ || !hold_->release || !hold_->release->pool) {
    return 0;
  }
  const auto & pool = hold_->release->pool;
  if (hold_->slot >= pool->slots.size()) {
    return 0;
  }
  return pool->slots[hold_->slot].capacity;
}

FrameLease FrameLease::retain(const std::string & consumer, int64_t now_ns) const
{
  if (!hold_ || !hold_->release || !hold_->release->pool) {
    return FrameLease();
  }
  const auto & pool = hold_->release->pool;
  std::lock_guard<std::mutex> lock(pool->mutex);
  if (hold_->slot >= pool->slots.size()) {
    return FrameLease();
  }
  if (pool->slots[hold_->slot].life != detail::SlotLife::kLeased ||
    pool->slot_hold_counts.find(hold_->slot) == pool->slot_hold_counts.end())
  {
    return FrameLease();
  }
  return detail::register_hold_locked(
    pool, hold_->slot, pool->slots[hold_->slot].meta.frame_id, consumer, now_ns);
}

FramePool::FramePool(size_t capacity, std::string name, int64_t watchdog_timeout_ns)
: state_(std::make_shared<detail::PoolState>())
{
  state_->name = std::move(name);
  state_->watchdog_timeout_ns = watchdog_timeout_ns;
  state_->slots.resize(capacity);
  for (size_t i = 0; i < capacity; ++i) {
    state_->slots[i].index = static_cast<uint32_t>(i);
    state_->slots[i].life = detail::SlotLife::kFree;
  }
}

FramePool::~FramePool()
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->release_callback = nullptr;
  state_->overdue_callback = nullptr;
}

size_t FramePool::capacity() const
{
  return state_->slots.size();
}

const std::string & FramePool::name() const
{
  return state_->name;
}

void FramePool::set_buffer(
  uint32_t slot_index, int dmabuf_fd, void * data, size_t capacity_bytes)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (slot_index >= state_->slots.size() ||
    state_->slot_hold_counts.find(slot_index) != state_->slot_hold_counts.end())
  {
    return;
  }
  auto & slot = state_->slots[slot_index];
  slot.dmabuf_fd = dmabuf_fd;
  slot.data = data;
  slot.capacity = capacity_bytes;
}

void FramePool::set_slot_driver_owned(uint32_t slot_index, bool owned)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (slot_index >= state_->slots.size()) {
    return;
  }
  auto & slot = state_->slots[slot_index];
  if (slot.life == detail::SlotLife::kQuarantined) {
    return;
  }
  if (owned) {
    if (slot.life == detail::SlotLife::kFree ||
      slot.life == detail::SlotLife::kCaptureOwned ||
      slot.life == detail::SlotLife::kReleasing)
    {
      slot.life = detail::SlotLife::kDriverOwned;
    }
  } else if (slot.life == detail::SlotLife::kDriverOwned) {
    slot.life = detail::SlotLife::kFree;
  }
}

bool FramePool::slot_driver_owned(uint32_t slot_index) const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  return slot_index < state_->slots.size() &&
         state_->slots[slot_index].life == detail::SlotLife::kDriverOwned;
}

bool FramePool::take_from_driver(uint32_t slot_index)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (slot_index >= state_->slots.size()) {
    return false;
  }
  auto & slot = state_->slots[slot_index];
  if (slot.life != detail::SlotLife::kDriverOwned) {
    return false;
  }
  slot.life = detail::SlotLife::kCaptureOwned;
  return true;
}

bool FramePool::mark_driver_owned(uint32_t slot_index)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (slot_index >= state_->slots.size()) {
    return false;
  }
  auto & slot = state_->slots[slot_index];
  if (slot.life != detail::SlotLife::kCaptureOwned &&
    slot.life != detail::SlotLife::kReleasing)
  {
    return false;
  }
  slot.life = detail::SlotLife::kDriverOwned;
  return true;
}

void FramePool::quarantine_slot(uint32_t slot_index)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (slot_index >= state_->slots.size()) {
    return;
  }
  state_->slots[slot_index].life = detail::SlotLife::kQuarantined;
}

bool FramePool::slot_quarantined(uint32_t slot_index) const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  return slot_index < state_->slots.size() &&
         state_->slots[slot_index].life == detail::SlotLife::kQuarantined;
}

void FramePool::set_high_priority_reserve(size_t reserved_slots)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->high_priority_reserve = reserved_slots;
}

size_t FramePool::high_priority_reserve() const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->high_priority_reserve;
}

FrameLease FramePool::begin_frame(
  uint32_t slot_index, const FrameMeta & meta, const std::string & consumer,
  int64_t now_ns)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (slot_index >= state_->slots.size()) {
    state_->stats.begin_busy++;
    return FrameLease();
  }
  auto & slot = state_->slots[slot_index];
  if (!can_start_hold(slot.life) ||
    state_->slot_hold_counts.find(slot_index) != state_->slot_hold_counts.end())
  {
    state_->stats.begin_busy++;
    return FrameLease();
  }
  auto & cs = state_->consumers[consumer];
  if (cs.unhealthy) {
    state_->stats.skipped_unhealthy++;
    cs.skipped_unhealthy++;
    return FrameLease();
  }
  slot.meta = meta;
  state_->stats.frames_started++;
  return detail::register_hold_locked(
    state_, slot_index, meta.frame_id, consumer, now_ns);
}

FrameLease FramePool::acquire(
  const FrameMeta & meta, const std::string & consumer, int64_t now_ns,
  FramePriority priority)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  auto & cs = state_->consumers[consumer];
  if (cs.unhealthy) {
    state_->stats.skipped_unhealthy++;
    cs.skipped_unhealthy++;
    return FrameLease();
  }
  size_t usable = 0;
  for (const auto & slot : state_->slots) {
    if (slot.life == detail::SlotLife::kFree) {
      usable++;
    }
  }
  if (usable == 0) {
    state_->stats.acquire_exhausted++;
    return FrameLease();
  }
  if (priority == FramePriority::kLow && usable <= state_->high_priority_reserve) {
    state_->stats.acquire_dropped_low_priority++;
    return FrameLease();
  }
  for (auto & slot : state_->slots) {
    if (slot.life == detail::SlotLife::kFree) {
      slot.meta = meta;
      state_->stats.frames_started++;
      state_->stats.acquire_ok++;
      return detail::register_hold_locked(
        state_, slot.index, meta.frame_id, consumer, now_ns);
    }
  }
  state_->stats.acquire_exhausted++;
  return FrameLease();
}

void FramePool::poll_watchdog(int64_t now_ns)
{
  std::vector<std::tuple<std::string, uint64_t, int64_t, uint32_t>> events;
  OverdueCallback callback;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->stats.watchdog_polls++;
    std::map<std::string, int64_t> oldest;
    for (auto & entry : state_->holds) {
      auto & record = entry.second;
      int64_t age = now_ns - record.acquired_ns;
      if (age < 0) {
        age = 0;
      }
      auto & current = oldest[record.consumer];
      if (age > current) {
        current = age;
      }
      if (!record.overdue && age > state_->watchdog_timeout_ns) {
        record.overdue = true;
        state_->stats.overdue_leases++;
        auto & cs = state_->consumers[record.consumer];
        cs.overdue++;
        cs.last_overdue_ns = now_ns;
        cs.unhealthy = true;
        if (record.slot < state_->slots.size() &&
          state_->slots[record.slot].life != detail::SlotLife::kQuarantined &&
          state_->slots[record.slot].life != detail::SlotLife::kDriverOwned)
        {
          state_->slots[record.slot].life = detail::SlotLife::kQuarantined;
        }
        events.emplace_back(record.consumer, record.frame_id, age, record.slot);
      }
    }
    for (auto & entry : state_->consumers) {
      const auto it = oldest.find(entry.first);
      entry.second.oldest_hold_ns = (it == oldest.end()) ? 0 : it->second;
    }
    callback = state_->overdue_callback;
  }
  if (callback) {
    for (const auto & event : events) {
      callback(
        std::get<0>(event), std::get<1>(event), std::get<2>(event), now_ns);
    }
  }
}

void FramePool::set_release_callback(ReleaseCallback callback)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->release_callback = std::move(callback);
}

void FramePool::set_overdue_callback(OverdueCallback callback)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->overdue_callback = std::move(callback);
}

void FramePool::set_watchdog_timeout_ns(int64_t timeout_ns)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->watchdog_timeout_ns = timeout_ns;
}

int64_t FramePool::watchdog_timeout_ns() const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->watchdog_timeout_ns;
}

bool FramePool::slot_free(uint32_t slot_index) const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  return slot_index < state_->slots.size() &&
         state_->slots[slot_index].life == detail::SlotLife::kFree;
}

size_t FramePool::free_slots() const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  size_t free_count = 0;
  for (const auto & slot : state_->slots) {
    if (slot.life == detail::SlotLife::kFree) {
      free_count++;
    }
  }
  return free_count;
}

FramePoolStats FramePool::stats() const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  FramePoolStats result = state_->stats;
  result.slots_free = 0;
  result.slots_leased = 0;
  result.slots_driver_owned = 0;
  result.slots_capture_owned = 0;
  result.slots_releasing = 0;
  result.slots_quarantined = 0;
  for (const auto & slot : state_->slots) {
    switch (slot.life) {
      case detail::SlotLife::kFree:
        result.slots_free++;
        break;
      case detail::SlotLife::kDriverOwned:
        result.slots_driver_owned++;
        break;
      case detail::SlotLife::kCaptureOwned:
        result.slots_capture_owned++;
        break;
      case detail::SlotLife::kLeased:
        result.slots_leased++;
        break;
      case detail::SlotLife::kReleasing:
        result.slots_releasing++;
        break;
      case detail::SlotLife::kQuarantined:
        result.slots_quarantined++;
        break;
    }
  }
  return result;
}

std::vector<ConsumerHealth> FramePool::consumer_health() const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  std::vector<ConsumerHealth> result;
  result.reserve(state_->consumers.size());
  for (const auto & entry : state_->consumers) {
    const auto & cs = entry.second;
    ConsumerHealth health;
    health.name = entry.first;
    health.acquired = cs.acquired;
    health.released = cs.released;
    health.outstanding = cs.outstanding;
    health.overdue = cs.overdue;
    health.skipped_unhealthy = cs.skipped_unhealthy;
    health.oldest_hold_ns = cs.oldest_hold_ns;
    health.last_overdue_ns = cs.last_overdue_ns;
    health.unhealthy = cs.unhealthy;
    result.push_back(std::move(health));
  }
  return result;
}
}  // namespace robot_webrtc::av
