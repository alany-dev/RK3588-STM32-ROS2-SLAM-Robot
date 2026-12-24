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
#include "robot_webrtc/av/webrtc/frame_meta.hpp"

#include <algorithm>
#include <cstdlib>
#include <utility>

namespace robot_webrtc::av
{
uint32_t rtp_timestamp_from_capture_mono_ns(int64_t capture_ts_mono_ns)
{
  if (capture_ts_mono_ns <= 0) {
    return 0;
  }
  const uint64_t ns = static_cast<uint64_t>(capture_ts_mono_ns);
  // Split seconds/remainder to avoid 64-bit overflow on long uptimes.
  const uint64_t seconds = ns / 1'000'000'000ULL;
  const uint64_t remainder = ns % 1'000'000'000ULL;
  const uint64_t ticks =
    seconds * kRtpVideoClockRate +
    (remainder * kRtpVideoClockRate) / 1'000'000'000ULL;
  return static_cast<uint32_t>(ticks & 0xFFFFFFFFULL);
}

FrameMetaRecord make_frame_meta_record(
  const VideoAccessUnit & unit,
  const PoseStamped & map_from_base,
  const PoseStamped & base_from_camera)
{
  const FrameMeta & meta = unit.meta;
  FrameMetaRecord record;
  record.frame_id = meta.frame_id != 0 ? meta.frame_id : unit.frame_id;
  record.sequence = meta.sequence != 0 ? meta.sequence : unit.sequence;
  record.capture_ts_mono_ns = meta.capture_ts_mono_ns != 0 ?
    meta.capture_ts_mono_ns : unit.capture_ts_mono_ns;
  record.ros_stamp_ns = meta.ros_stamp_ns != 0 ?
    meta.ros_stamp_ns : unit.ros_stamp_ns;
  record.encode_done_ts_mono_ns = unit.done_ts_mono_ns;
  record.rtp_timestamp = rtp_timestamp_from_capture_mono_ns(record.capture_ts_mono_ns);
  record.width = meta.width != 0 ? meta.width : unit.width;
  record.height = meta.height != 0 ? meta.height : unit.height;
  record.keyframe = unit.keyframe;
  record.camera_model = meta.camera_model;
  record.ros_frame_id = meta.ros_frame_id;
  record.calibration_version = meta.calibration_version;
  record.eis_valid = meta.eis.valid;
  for (size_t i = 0; i < 9; ++i) {
    record.k_stab[i] = meta.eis.k_stab[i];
    record.virtual_rotation[i] = meta.eis.virtual_rotation[i];
  }
  record.source_crop = meta.eis.source_crop;
  if (record.source_crop.width == 0 || record.source_crop.height == 0) {
    record.source_crop = meta.crop;
  }
  if (record.source_crop.width == 0 || record.source_crop.height == 0) {
    record.source_crop = CropRect{0, 0, record.width, record.height};
  }
  record.lookahead_frames = meta.eis.lookahead_frames;
  record.warp_rows = meta.eis.warp_rows;
  record.k_stab_version = !meta.eis.calibration_version.empty() ?
    meta.eis.calibration_version : meta.calibration_version;
  record.map_from_base = map_from_base;
  record.base_from_camera = base_from_camera;
  return record;
}

FrameMetaRingBuffer::FrameMetaRingBuffer(int64_t window_ns, size_t max_records)
: window_ns_(std::max<int64_t>(window_ns, 1)),
  max_records_(std::max<size_t>(max_records, 1))
{
}

void FrameMetaRingBuffer::push(const FrameMetaRecord & record)
{
  std::lock_guard<std::mutex> lock(mutex_);
  records_.push_back(record);
  const int64_t newest_ts = records_.back().capture_ts_mono_ns;
  while (!records_.empty() &&
    newest_ts - records_.front().capture_ts_mono_ns > window_ns_)
  {
    records_.pop_front();
  }
  while (records_.size() > max_records_) {
    records_.pop_front();
  }
}

bool FrameMetaRingBuffer::find_by_rtp_timestamp(
  uint32_t rtp_timestamp, FrameMetaRecord & out, uint32_t tolerance) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  bool found = false;
  uint32_t best_distance = 0;
  for (const FrameMetaRecord & record : records_) {
    const int32_t signed_diff = static_cast<int32_t>(
      rtp_timestamp - record.rtp_timestamp);
    const uint32_t distance = static_cast<uint32_t>(
      signed_diff < 0 ? -static_cast<int64_t>(signed_diff) : signed_diff);
    if (distance <= tolerance && (!found || distance < best_distance)) {
      found = true;
      best_distance = distance;
      out = record;
    }
  }
  return found;
}

bool FrameMetaRingBuffer::find_by_capture_ts(
  int64_t capture_ts_mono_ns, FrameMetaRecord & out) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  bool found = false;
  int64_t best_distance = 0;
  for (const FrameMetaRecord & record : records_) {
    const int64_t distance = std::llabs(record.capture_ts_mono_ns - capture_ts_mono_ns);
    if (!found || distance < best_distance) {
      found = true;
      best_distance = distance;
      out = record;
    }
  }
  return found;
}

bool FrameMetaRingBuffer::latest(FrameMetaRecord & out) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (records_.empty()) {
    return false;
  }
  out = records_.back();
  return true;
}

size_t FrameMetaRingBuffer::size() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return records_.size();
}

void FrameMetaRingBuffer::clear()
{
  std::lock_guard<std::mutex> lock(mutex_);
  records_.clear();
}
}  // namespace robot_webrtc::av
