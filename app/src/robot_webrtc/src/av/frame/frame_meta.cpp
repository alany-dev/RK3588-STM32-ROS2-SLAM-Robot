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
#include "robot_webrtc/av/frame/frame_meta.hpp"

namespace robot_webrtc::av
{
const char * pixel_format_name(PixelFormat format)
{
  switch (format) {
    case PixelFormat::NV12:
      return "nv12";
  }
  return "unknown";
}

FrameMeta make_capture_meta(const CaptureMetaParams & params)
{
  FrameMeta meta;
  meta.frame_id = params.frame_id;
  meta.sequence = params.sequence;
  meta.capture_ts_mono_ns = params.capture_ts_mono_ns;
  meta.ros_stamp_ns = params.capture_ts_mono_ns + params.clock_offset_ns;
  meta.width = params.width;
  meta.height = params.height;
  meta.stride = params.stride;
  meta.aligned_height = params.aligned_height;
  meta.buffer_bytes = params.buffer_bytes;
  meta.uv_offset = params.uv_offset;
  meta.format = PixelFormat::NV12;
  meta.crop = CropRect{0, 0, params.width, params.height};
  meta.eis.valid = false;
  meta.eis.calibration_version = params.calibration_version;
  meta.ros_frame_id = params.ros_frame_id;
  meta.camera_model = params.camera_model;
  meta.calibration_version = params.calibration_version;
  return meta;
}

bool crop_is_full_frame(const FrameMeta & meta)
{
  return meta.crop.x == 0 && meta.crop.y == 0 &&
         meta.crop.width == meta.width && meta.crop.height == meta.height;
}

bool frame_meta_consistent(const FrameMeta & meta)
{
  if (meta.width == 0 || meta.height == 0) {
    return false;
  }
  if (meta.stride < meta.width) {
    return false;
  }
  if (meta.stride % 2 != 0) {
    return false;
  }
  if (meta.aligned_height < meta.height) {
    return false;
  }
  const size_t expected_uv = static_cast<size_t>(meta.stride) * meta.aligned_height;
  if (meta.uv_offset != expected_uv) {
    return false;
  }
  if (meta.buffer_bytes < expected_uv + expected_uv / 2) {
    return false;
  }
  if (meta.crop.width == 0 || meta.crop.height == 0) {
    return false;
  }
  if (meta.crop.x > meta.width || meta.crop.y > meta.height ||
    meta.crop.width > meta.width - meta.crop.x ||
    meta.crop.height > meta.height - meta.crop.y)
  {
    return false;
  }
  if (meta.format != PixelFormat::NV12) {
    return false;
  }
  if (meta.frame_id == 0) {
    return false;
  }
  return true;
}
}  // namespace robot_webrtc::av
