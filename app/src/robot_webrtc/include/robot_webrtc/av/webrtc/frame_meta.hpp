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
#include <deque>
#include <mutex>
#include <string>

#include "robot_webrtc/av/encode/video_encoder.hpp"
#include "robot_webrtc/av/frame/frame_meta.hpp"

namespace robot_webrtc::av
{
constexpr uint32_t kRtpVideoClockRate = 90'000;

// RTP timestamp derived from the capture SOF on CLOCK_MONOTONIC: the 90 kHz
// clock is the monotonic clock scaled to 90 kHz and truncated to 32 bits, so
// the browser can map rVFC rtpTimestamp back to the capture timestamp carried
// in frame_meta without a clock-offset estimate.
uint32_t rtp_timestamp_from_capture_mono_ns(int64_t capture_ts_mono_ns);

struct PoseStamped
{
  bool valid = false;
  std::string target_frame;
  std::string source_frame;
  int64_t stamp_ns = 0;
  double translation[3] = {0.0, 0.0, 0.0};
  // Quaternion x, y, z, w.
  double rotation[4] = {0.0, 0.0, 0.0, 1.0};
};

// One lightweight frame_meta record sent over av-control at video rate.
struct FrameMetaRecord
{
  uint64_t frame_id = 0;
  uint64_t sequence = 0;
  uint32_t rtp_timestamp = 0;
  int64_t capture_ts_mono_ns = 0;
  int64_t ros_stamp_ns = 0;
  int64_t encode_done_ts_mono_ns = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  bool keyframe = false;
  std::string camera_model;
  std::string ros_frame_id;
  std::string calibration_version;
  bool eis_valid = false;
  float k_stab[9] = {1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F};
  float virtual_rotation[9] = {1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F};
  CropRect source_crop;
  uint32_t lookahead_frames = 0;
  uint32_t warp_rows = 0;
  std::string k_stab_version;
  PoseStamped map_from_base;
  PoseStamped base_from_camera;
};

FrameMetaRecord make_frame_meta_record(
  const VideoAccessUnit & unit,
  const PoseStamped & map_from_base = PoseStamped{},
  const PoseStamped & base_from_camera = PoseStamped{});

// Bounded 1-2 s lookback table used for metadata diagnostics and for tests of
// the same lookup the Web buffer performs by RTP timestamp.
class FrameMetaRingBuffer
{
public:
  explicit FrameMetaRingBuffer(
    int64_t window_ns = 1'500'000'000LL, size_t max_records = 256);

  void push(const FrameMetaRecord & record);
  // Nearest record within `tolerance` RTP ticks (wrap-safe). Default exact.
  bool find_by_rtp_timestamp(
    uint32_t rtp_timestamp, FrameMetaRecord & out,
    uint32_t tolerance = 0) const;
  bool find_by_capture_ts(int64_t capture_ts_mono_ns, FrameMetaRecord & out) const;
  bool latest(FrameMetaRecord & out) const;
  size_t size() const;
  void clear();

private:
  mutable std::mutex mutex_;
  std::deque<FrameMetaRecord> records_;
  int64_t window_ns_;
  size_t max_records_;
};
}  // namespace robot_webrtc::av
