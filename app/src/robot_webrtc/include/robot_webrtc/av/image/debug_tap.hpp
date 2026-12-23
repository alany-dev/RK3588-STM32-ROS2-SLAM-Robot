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

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "robot_webrtc/av/frame/frame_pool.hpp"
#include "robot_webrtc/common/time/frame_pacer.hpp"
#include "robot_webrtc/av/image/image_convert.hpp"

namespace robot_webrtc::av
{
using common::FramePacer;

enum class TapOfferResult
{
  kAccepted,
  kNoSubscriber,
  kRateLimited,
  kInvalidLease,
};

struct DebugTapStats
{
  uint64_t offers = 0;
  uint64_t accepted = 0;
  uint64_t replaced_latest = 0;
  uint64_t dropped_no_subscriber = 0;
  uint64_t dropped_rate_limited = 0;
  uint64_t taken = 0;
  uint64_t published = 0;
  uint64_t publish_failed = 0;
  uint64_t rgb_bytes_copied = 0;
};

// On-demand, rate-limited, latest-only debug image tap.
//
// The capture/encode path calls offer() and never blocks on publication: the
// tap retains one lease at most, replacing the previous un-taken frame.  A
// separate publisher thread calls take() and performs the copy/convert and
// ROS publication outside the capture path.
class DebugTap
{
public:
  DebugTap(size_t width, size_t height, int64_t min_period_ns);

  // Offer a lease from the main pipeline.  Only when subscribers_exist is
  // true and the pacer accepts is the lease retained; the previous retained
  // frame (if any) is replaced and released immediately.
  TapOfferResult offer(
    const FrameLease & lease, int64_t now_ns, bool subscribers_exist);

  // Move the retained lease out (latest-only).  Returns an invalid lease when
  // nothing is pending.
  FrameLease take();

  // Convert one taken frame to packed rgb8.  Returns false on error.  Performs
  // the DMA-BUF CPU sync around the read when the lease carries a dma-buf.
  bool convert_to_rgb8(
    const FrameLease & lease, std::vector<uint8_t> & rgb_data, std::string & error);

  // Publisher feedback: count a successful or failed ROS publication.
  void note_publish(bool success);

  void reset();
  DebugTapStats stats() const;

private:
  mutable std::mutex mutex_;
  size_t width_ = 0;
  size_t height_ = 0;
  FramePacer pacer_;
  FrameLease latest_;
  DebugTapStats stats_;
};
}  // namespace robot_webrtc::av
