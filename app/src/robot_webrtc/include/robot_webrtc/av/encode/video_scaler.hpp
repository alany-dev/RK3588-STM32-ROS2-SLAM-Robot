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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "robot_webrtc/av/frame/frame_pool.hpp"
#include "robot_webrtc/common/fallback/degradation.hpp"
#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{
struct VideoScalerConfig
{
  // Use RGA when the build has it; otherwise (or on RGA failure) the CPU NV12
  // bilinear path is used.
  bool prefer_hardware = true;
  std::string dma_heap = "/dev/dma_heap/cma";
  size_t output_buffers = 6;
  common::NowFn now_fn = common::monotonic_now_ns;
  // Ticket 22 RGA health: 3 consecutive failures or a single 1 s timeout
  // switch to the CPU path; recovery probes every 30 s with exponential
  // backoff up to 300 s and requires 2 healthy windows 1 s apart.
  int failure_threshold = 3;
  int64_t failure_timeout_ns = 1'000'000'000LL;
  common::FallbackConfig recovery;
};

struct VideoScalerStatus
{
  bool hardware_built = false;
  bool hardware_requested = false;
  bool hardware_active = false;
  bool fallback_active = false;
  bool manual_hold = false;
  std::string error;
  uint64_t rga_failures = 0;
  uint64_t fallbacks = 0;
  uint64_t recoveries = 0;
};

// Scales one NV12 FrameLease to the requested geometry for the quality ladder
// and manual media_config resolution changes. The returned lease owns a
// bounded-pool buffer and preserves frame identity, capture timestamps, EIS
// metadata and camera identity from the source frame.
class VideoScaler
{
public:
  virtual ~VideoScaler() = default;
  virtual const char * name() const = 0;
  virtual bool scale(
    const FrameLease & source, uint32_t width, uint32_t height,
    FrameLease & out, std::string & error) = 0;
  virtual VideoScalerStatus status() const {return VideoScalerStatus{};}
  virtual bool apply_manual_action(
    const std::string & action, std::string & error)
  {
    (void)action;
    error = "scaler manual action unsupported";
    return false;
  }
  virtual void force_fallback_for_test(const std::string & error)
  {
    (void)error;
  }
};

// Production scaler: RGA imresize when built with ROBOT_WEBRTC_HAVE_RGA,
// otherwise a CPU bilinear/nearest NV12 scaler. RGA allocation failures fall
// back to the CPU path for the same frame.
std::unique_ptr<VideoScaler> make_nv12_video_scaler(
  const VideoScalerConfig & config, std::string & error);

// Pure helper used by the software fallback and tests.
void scale_nv12_software(
  const uint8_t * source, uint32_t source_width, uint32_t source_height,
  uint32_t source_stride, uint32_t source_aligned_height,
  uint8_t * destination, uint32_t target_width, uint32_t target_height,
  uint32_t target_stride, uint32_t target_aligned_height);

uint32_t align16(uint32_t value);
}  // namespace robot_webrtc::av
