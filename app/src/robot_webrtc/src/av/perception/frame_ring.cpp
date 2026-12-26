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
#include "robot_webrtc/av/perception/frame_ring.hpp"

#include <cstring>
#include <mutex>
#include <utility>

#include "robot_webrtc/av/frame/frame_pool.hpp"

namespace robot_webrtc::av
{
struct SharedFrameRing::State
{
  struct Slot
  {
    SharedFrame frame;
    bool free = true;
  };
  explicit State(size_t cap)
  : capacity(cap == 0 ? 1 : cap), slots(capacity) {}
  const size_t capacity;
  mutable std::mutex mutex;
  std::vector<Slot> slots;
  uint64_t acquired = 0;
  uint64_t released = 0;
  uint64_t rejected_full = 0;
};

SharedFrameRing::SharedFrameRing(size_t capacity)
: state_(std::make_shared<State>(capacity))
{}

SharedFrameRing::~SharedFrameRing() = default;

std::shared_ptr<const SharedFrame> SharedFrameRing::copy_from(
  const FrameLease & lease, std::string & error)
{
  if (!lease.valid() || lease.data() == nullptr) {
    error = "invalid frame lease";
    return nullptr;
  }
  const FrameMeta & meta = lease.meta();
  if (meta.format != PixelFormat::NV12 || meta.width == 0 || meta.height == 0 ||
    meta.stride < meta.width || meta.aligned_height < meta.height ||
    meta.uv_offset == 0 || meta.buffer_bytes == 0)
  {
    error = "lease is not a complete NV12 frame";
    return nullptr;
  }
  const size_t luma_bytes =
    static_cast<size_t>(meta.stride) * static_cast<size_t>(meta.aligned_height);
  if (meta.uv_offset != luma_bytes ||
    meta.uv_offset + luma_bytes / 2 > meta.buffer_bytes)
  {
    error = "lease NV12 plane layout is out of range";
    return nullptr;
  }
  auto state = state_;

  size_t slot_index = 0;
  bool found = false;
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    for (size_t i = 0; i < state->slots.size(); ++i) {
      if (state->slots[i].free) {
        slot_index = i;
        found = true;
        break;
      }
    }
    if (!found) {
      state->rejected_full++;
      error = "perception frame ring is full";
      return nullptr;
    }
    state->slots[slot_index].free = false;
    state->acquired++;
  }

  // Copy outside the lock: the slot is exclusively ours until the shared_ptr
  // deleter marks it free again.  Never reuse an unreferenced slot in place.
  State::Slot & slot = state->slots[slot_index];
  slot.frame.meta = meta;
  slot.frame.nv12.resize(meta.buffer_bytes);
  std::memcpy(slot.frame.nv12.data(), lease.data(), meta.buffer_bytes);
  const SharedFrame * raw = &slot.frame;
  auto deleter = [state, slot_index](const SharedFrame *) {
      std::lock_guard<std::mutex> lock(state->mutex);
      state->slots[slot_index].free = true;
      state->slots[slot_index].frame.nv12.clear();
      state->slots[slot_index].frame.meta = FrameMeta{};
      state->released++;
    };
  return std::shared_ptr<const SharedFrame>(raw, deleter);
}

size_t SharedFrameRing::capacity() const {return state_->capacity;}

size_t SharedFrameRing::in_use() const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  size_t count = 0;
  for (const auto & slot : state_->slots) {
    if (!slot.free) {
      ++count;
    }
  }
  return count;
}

uint64_t SharedFrameRing::acquired() const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->acquired;
}

uint64_t SharedFrameRing::released() const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->released;
}

uint64_t SharedFrameRing::rejected_full() const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->rejected_full;
}
}  // namespace robot_webrtc::av
