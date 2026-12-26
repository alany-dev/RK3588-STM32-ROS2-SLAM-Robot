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
#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/av/frame/frame_meta.hpp"

namespace robot_webrtc::av
{
class FrameLease;

// One AI-owned copy of a stabilized NV12 frame.  The inference stage copies
// the pixels instead of retaining EIS/capture FrameLease holds, so a slow AI
// branch can never starve the camera, EIS or encoding pools.
struct SharedFrame
{
  FrameMeta meta;
  std::vector<uint8_t> nv12;
};

// Bounded shared frame ring between the dispatcher and the two model worker
// pools.  A slot stays alive while any worker or pending result references
// the returned shared_ptr; when the last reference is dropped the slot is
// recycled.  copy_from() never waits for a consumer: the hard cap drops the
// newest candidate and reports a full ring.
class SharedFrameRing
{
public:
  explicit SharedFrameRing(size_t capacity);
  ~SharedFrameRing();
  SharedFrameRing(const SharedFrameRing &) = delete;
  SharedFrameRing & operator=(const SharedFrameRing &) = delete;

  // Copy the NV12 bytes of `lease` into a free slot.  Returns nullptr and
  // sets `error` when the ring is full or the lease is not a well-formed
  // NV12 frame.  The lease is not retained after return.
  std::shared_ptr<const SharedFrame> copy_from(
    const FrameLease & lease, std::string & error);

  size_t capacity() const;
  size_t in_use() const;
  uint64_t acquired() const;
  uint64_t released() const;
  uint64_t rejected_full() const;

private:
  struct State;
  std::shared_ptr<State> state_;
};
}  // namespace robot_webrtc::av
