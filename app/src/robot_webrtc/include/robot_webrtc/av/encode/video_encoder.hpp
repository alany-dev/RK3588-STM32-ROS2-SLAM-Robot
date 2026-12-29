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
#include "robot_webrtc/av/frame/frame_pool.hpp"

namespace robot_webrtc::av
{
// Encoder settings shared by the MPP backend and the stage.  Defaults match
// the board baseline from ticket 04: H.264 constrained baseline, CBR 4 Mbps,
// one-second GOP, no B frames, low-delay byte split.  A geometry of 0 keeps
// the encoder lazy: it adopts the first frame it receives and reconfigures when
// the input geometry changes (EIS bypass 1080p vs stabilized 1536x864).
struct VideoEncoderConfig
{
  int width = 0;
  int height = 0;
  int fps = 30;
  int bitrate_bps = 4'000'000;
  // 0 selects gop_frames = fps (one second at the configured frame rate).
  int gop_frames = 0;
  int level = 40;
  bool low_delay_split = true;
  int split_arg = 8192;
  // Backend input limit.  The encoder refuses new frames while this many
  // frames are still in flight; the stage then drops input and requests IDR.
  uint32_t max_in_flight = 4;

  int resolved_gop_frames() const
  {
    return gop_frames > 0 ? gop_frames : (fps > 0 ? fps : 30);
  }
};

// One complete Annex-B H.264 access unit plus the frame metadata the transport
// needs for RTP timestamps and frame_meta records.
struct VideoAccessUnit
{
  std::vector<uint8_t> data;
  bool keyframe = false;
  uint64_t frame_id = 0;
  uint64_t sequence = 0;
  int64_t capture_ts_mono_ns = 0;
  int64_t ros_stamp_ns = 0;
  int64_t submit_ts_mono_ns = 0;
  int64_t done_ts_mono_ns = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  // Capture/EIS sidecar copied from the input FrameLease; the WebRTC frame_meta
  // record is derived from it without retaining the pixel buffer.
  FrameMeta meta;

  size_t size_bytes() const {return data.size();}
};

struct VideoEncoderStats
{
  uint64_t frames_submitted = 0;
  uint64_t frames_encoded = 0;
  uint64_t packets = 0;
  uint64_t bytes_out = 0;
  uint64_t keyframes = 0;
  uint64_t put_failures = 0;
  uint64_t keyframe_requests = 0;
  uint64_t idr_requests_applied = 0;
  uint64_t reconfigures = 0;
  uint64_t in_flight = 0;
  uint64_t buffers_imported = 0;
  uint64_t buffers_copied = 0;
};

// H.264 encoder seam.  The implementation is hardware-specific (Rockchip MPP
// today, software fallback later) and never exposes third-party headers
// through this public API.  All methods except stats(), is_open(), width() and
// height() are called from the encoder thread.
class VideoEncoder
{
public:
  virtual ~VideoEncoder() = default;

  virtual const char * name() const = 0;

  // With width/height set to 0, open() may defer hardware allocation until
  // the first frame supplies a geometry; immediate failures still return false.
  virtual bool open(const VideoEncoderConfig & config, std::string & error) = 0;

  // Apply new bitrate/fps/GOP/geometry settings between frames.  Always
  // requests that the next frame be an IDR.
  virtual bool reconfigure(
    const VideoEncoderConfig & config, std::string & error) = 0;

  // Submit one frame.  The backend keeps the lease alive until the complete
  // access unit has been emitted and the encoder returned the input frame.
  // Never blocks on output; returns false when the input cannot be accepted.
  virtual bool putFrame(const FrameLease & lease, std::string & error) = 0;

  // Drain one complete access unit without blocking.
  virtual bool pollAccessUnit(VideoAccessUnit & out) = 0;

  // Request an IDR on the next encoded frame.  Coalesced with any pending
  // request; callers may invoke it for PLI, a new viewer, or after a drop.
  virtual void requestKeyframe() = 0;

  virtual void close() = 0;
  virtual bool is_open() const = 0;
  virtual uint32_t width() const = 0;
  virtual uint32_t height() const = 0;
  virtual VideoEncoderStats stats() const = 0;

  uint64_t inFlightFrames() const {return stats().in_flight;}
};

// Returns the production H.264 encoder.  Hosts without Rockchip MPP get a
// null pointer and a human-readable error instead of a build failure.
std::unique_ptr<VideoEncoder> make_h264_video_encoder(std::string & error);

// Returns the software fallback H.264 encoder (libx264 through FFmpeg
// libavcodec).  Returns nullptr with an error when the build lacks FFmpeg or
// the runtime lacks libx264, which deployment validation treats as an error.
std::unique_ptr<VideoEncoder> make_software_h264_video_encoder(std::string & error);
bool software_h264_encoder_available();
}  // namespace robot_webrtc::av
