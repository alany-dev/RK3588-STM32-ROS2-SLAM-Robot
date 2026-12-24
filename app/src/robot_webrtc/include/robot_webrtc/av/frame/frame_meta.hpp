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
#include <string>

namespace robot_webrtc::av
{
enum class PixelFormat : uint32_t
{
  NV12 = 0,
};

const char * pixel_format_name(PixelFormat format);

struct CropRect
{
  uint32_t x = 0;
  uint32_t y = 0;
  uint32_t width = 0;
  uint32_t height = 0;

  bool operator==(const CropRect & other) const
  {
    return x == other.x && y == other.y && width == other.width && height == other.height;
  }
};

// Per-frame geometric transform written by EIS.  When `valid` is false the
// frame is passed through untouched and the matrix must be treated as identity.
struct EisTransform
{
  bool valid = false;
  float matrix[9] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
  std::string calibration_version;

  // Traceable EIS metadata (ticket 08).  When valid is false these remain at
  // their identity/default values and the frame is an unwarped capture frame.
  float k_stab[9] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
  // Rotation applied at the frame SOF: virtual (stabilized) -> source camera.
  float virtual_rotation[9] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
  // 80% source crop rectangle; the output buffer is source_crop.width x
  // source_crop.height at 1:1 pixels (for example 1536x864 from 1920x1080).
  CropRect source_crop;
  uint32_t lookahead_frames = 0;
  uint32_t warp_rows = 0;
  double imu_time_offset_sec = 0.0;
  double imu_rate_hz = 0.0;
  // Raw CLOCK_MONOTONIC timestamp of the gyro sample closest to the frame SOF
  // after applying imu_time_offset_sec.
  int64_t imu_sample_ts_mono_ns = 0;
};

// Sidecar metadata that travels with a FrameLease.  Geometry and timestamps
// never depend on the pixel format or the transport that carries the lease.
struct FrameMeta
{
  // Monotonic 64-bit frame identity allocated once per delivered frame.
  uint64_t frame_id = 0;
  // Monotonic per-capture sequence (driver sequence for captured frames).
  uint64_t sequence = 0;
  // V4L2 SOF / exposure-start timestamp on CLOCK_MONOTONIC.
  int64_t capture_ts_mono_ns = 0;
  // capture_ts_mono_ns plus the measured monotonic-to-realtime offset.
  int64_t ros_stamp_ns = 0;

  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t stride = 0;
  uint32_t aligned_height = 0;
  size_t buffer_bytes = 0;
  // Byte offset of the interleaved NV12 UV plane (stride * aligned_height).
  size_t uv_offset = 0;
  PixelFormat format = PixelFormat::NV12;

  // Full frame by default; EIS/crop stages narrow it without touching pixels.
  CropRect crop;
  EisTransform eis;

  // ROS header.frame_id and camera identity.
  std::string ros_frame_id;
  std::string camera_model;
  std::string calibration_version;

  // Stage timestamps on CLOCK_MONOTONIC; zero means "not reached yet".
  int64_t eis_done_ts_mono_ns = 0;
  int64_t encode_submit_ts_mono_ns = 0;
  int64_t encode_done_ts_mono_ns = 0;
  int64_t ai_submit_ts_mono_ns = 0;
  int64_t ai_done_ts_mono_ns = 0;
};

struct CaptureMetaParams
{
  uint64_t frame_id = 0;
  uint64_t sequence = 0;
  int64_t capture_ts_mono_ns = 0;
  int64_t clock_offset_ns = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t stride = 0;
  uint32_t aligned_height = 0;
  size_t buffer_bytes = 0;
  size_t uv_offset = 0;
  std::string ros_frame_id;
  std::string camera_model;
  std::string calibration_version;
};

// Build consistent captured-frame metadata.  EIS starts bypassed (valid=false)
// and the crop rectangle covers the full negotiated frame.
FrameMeta make_capture_meta(const CaptureMetaParams & params);

// True when geometry, stride, UV offset, buffer size and crop are mutually
// consistent.  Used by tests and by the capture path as a sanity check.
bool frame_meta_consistent(const FrameMeta & meta);

// True when the frame still carries a full, in-bounds crop rectangle.
bool crop_is_full_frame(const FrameMeta & meta);
}  // namespace robot_webrtc::av
