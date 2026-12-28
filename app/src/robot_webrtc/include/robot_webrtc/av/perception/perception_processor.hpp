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

#include "robot_webrtc/av/perception/av_perception_codec.hpp"
#include "robot_webrtc/av/perception/byte_track.hpp"
#include "robot_webrtc/av/perception/perception_compensation.hpp"
#include "robot_webrtc/av/perception/perception_postprocess.hpp"
#include "robot_webrtc/av/perception/perception_stage.hpp"
#include "robot_webrtc/av/perception/seg_decode.hpp"
#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{
// Single source of defaults for the post-processing / tracking / fusion /
// compensation / av-perception pipeline (ticket 20).  The AV node derives its
// declare_parameter defaults from a default-constructed instance.
struct PerceptionProcessorConfig
{
  // Seg decoder (ticket 19 production recommendation: 640 letterbox, Model
  // mask, 4 A76 threads, SIMD/fast-bilinear/reuse enabled).
  float seg_conf_threshold = 0.001f;
  float seg_iou_threshold = 0.7f;
  int seg_max_det = 300;
  int seg_nc = 80;
  int seg_n_coeff = 32;
  bool seg_want_masks = true;
  MaskMode seg_mask_mode = MaskMode::kModel;
  int seg_threads = 4;
  bool seg_simd = true;
  bool seg_fast_bilinear = true;
  bool seg_reuse_output = true;
  AffinityMode seg_worker_affinity = AffinityMode::kA76;
  // Dynamic robot classes from the metric3d reference (person, bicycle, car,
  // motorcycle, bus, truck).  Other COCO classes are not tracked/published.
  std::vector<int> class_filter = {0, 1, 2, 3, 5, 7};

  // Fusion grid: 1/4 of the stabilized frame (384x216 for 1536x864).
  int grid_scale = 4;
  // Intrinsics fallback used only when the frame does not carry a valid EIS
  // K_stab (fx/fy must be > 0 and cx/cy in range).
  double fallback_fx = 0.0;
  double fallback_fy = 0.0;
  double fallback_cx = 0.0;
  double fallback_cy = 0.0;
  bool use_frame_k_stab = true;
  // A model depth result is valid only when it has at least this fraction of
  // in-range pixels; otherwise the frame is published seg-only and the plane /
  // velocity windows are reset (no stale depth reuse).
  double min_depth_valid_ratio = 0.02;

  // Published depth grid (<= 192x108 uint16 millimetres).
  uint32_t depth_publish_width = 192;
  uint32_t depth_publish_height = 108;

  TrackerConfig tracker;
  PostprocessParams postprocess;
  CompensationPolicy compensation;
  PerceptionSerializeLimits serialize_limits;

  // Velocity uncertainty floors: valid Theil-Sen sigma is floored at 0.05
  // m/s; preliminary estimates (insufficient window) use 0.5 m/s.
  double valid_sigma_floor_mps = 0.05;
  double preliminary_sigma_mps = 0.5;

  size_t max_publish_objects = 64;
  bool publish_masks = true;
  common::NowFn now_fn = common::monotonic_now_ns;
};

struct PerceptionProcessorStats
{
  uint64_t frames_in = 0;
  uint64_t frames_published = 0;
  uint64_t frames_dropped_ttl = 0;
  uint64_t frames_invalid = 0;
  uint64_t serialization_errors = 0;
  uint64_t seg_ok_frames = 0;
  uint64_t seg_failed_frames = 0;
  uint64_t seg_decode_failures = 0;
  uint64_t depth_valid_frames = 0;
  uint64_t depth_missing_frames = 0;
  uint64_t depth_invalid_frames = 0;
  uint64_t depth_decode_failures = 0;
  uint64_t depth_recovery_resets = 0;
  uint64_t tracked_objects = 0;
  uint64_t active_objects = 0;
  uint64_t lost_objects = 0;
  uint64_t plane_valid_frames = 0;
  uint64_t objects_with_3d = 0;
  uint64_t objects_compensated = 0;
  uint64_t objects_predicted = 0;
  uint64_t objects_live_draw = 0;
  uint64_t objects_omitted = 0;
  uint64_t objects_truncated = 0;
  uint64_t messages_degraded = 0;
  uint64_t messages_masks_dropped = 0;
  uint64_t messages_objects_dropped = 0;
  uint64_t messages_depth_downsampled = 0;
  uint64_t masks_dropped_total = 0;
  uint64_t objects_dropped_total = 0;
  uint64_t total_bytes = 0;
  uint64_t max_message_bytes = 0;
  uint64_t last_message_bytes = 0;
  uint64_t last_frame_id = 0;
  int64_t last_publish_ts_mono_ns = 0;
  double last_depth_age_ms = 0.0;
  double last_compensation_ms = 0.0;
  bool last_depth_valid = false;
  uint64_t last_depth_frame_id = 0;
  std::string last_comp_mode = "none";
  // Capture SOF -> av-perception publish (the sole hard gate) and per-stage
  // windowed percentiles in milliseconds.
  double publish_ms_p50 = 0.0;
  double publish_ms_p95 = 0.0;
  double publish_ms_p99 = 0.0;
  double publish_ms_max = 0.0;
  double seg_ms_p50 = 0.0;
  double seg_ms_p95 = 0.0;
  double seg_ms_p99 = 0.0;
  double depth_ms_p50 = 0.0;
  double depth_ms_p95 = 0.0;
  double depth_ms_p99 = 0.0;
  double track_ms_p50 = 0.0;
  double track_ms_p95 = 0.0;
  double track_ms_p99 = 0.0;
  double plane_ms_p50 = 0.0;
  double plane_ms_p95 = 0.0;
  double plane_ms_p99 = 0.0;
  double target_ms_p50 = 0.0;
  double target_ms_p95 = 0.0;
  double target_ms_p99 = 0.0;
  double speed_ms_p50 = 0.0;
  double speed_ms_p95 = 0.0;
  double speed_ms_p99 = 0.0;
  double compensation_ms_p50 = 0.0;
  double compensation_ms_p95 = 0.0;
  double compensation_ms_p99 = 0.0;
  double codec_ms_p50 = 0.0;
  double codec_ms_p95 = 0.0;
  double codec_ms_p99 = 0.0;
  // Combined per-frame segments for the AI branch of media_stats:
  // postprocess = seg decode + depth decode; fusion = plane + target + speed.
  double postprocess_ms_p50 = 0.0;
  double postprocess_ms_p95 = 0.0;
  double postprocess_ms_p99 = 0.0;
  double fusion_ms_p50 = 0.0;
  double fusion_ms_p95 = 0.0;
  double fusion_ms_p99 = 0.0;
  // Capture SOF -> AI stage submit wait (includes EIS/dispatch latency).
  double dispatch_wait_ms_p50 = 0.0;
  double dispatch_wait_ms_p95 = 0.0;
  double dispatch_wait_ms_p99 = 0.0;
  // Actual sampled counts of each rolling LatencyStats window (not the
  // lifetime frame counters above); AI media_stats summaries use these.
  uint64_t publish_ms_count = 0;
  uint64_t seg_ms_count = 0;
  uint64_t depth_ms_count = 0;
  uint64_t track_ms_count = 0;
  uint64_t plane_ms_count = 0;
  uint64_t target_ms_count = 0;
  uint64_t speed_ms_count = 0;
  uint64_t compensation_ms_count = 0;
  uint64_t codec_ms_count = 0;
  uint64_t postprocess_ms_count = 0;
  uint64_t fusion_ms_count = 0;
  uint64_t dispatch_wait_ms_count = 0;
};

struct PerceptionProcessorOutput
{
  bool published = false;
  std::vector<uint8_t> message;
  int64_t publish_ts_ns = 0;
  PerceptionSerializationResult serialization;
  uint64_t frame_id = 0;
  size_t object_count = 0;
  bool depth_valid = false;
  std::string comp_mode = "none";
  std::string error;
};

// ROS-free fused perception pipeline: seg decode (2D masks) -> ByteTrack ->
// same-frame depth decode -> metric3d road plane / target 3D / Theil-Sen
// world velocity -> publish/display-time ego + target-motion compensation ->
// bounded av-perception binary message.  process() is called on one owner
// thread from the PerceptionStage sink; status() may be polled from another
// thread.
class PerceptionProcessor
{
public:
  explicit PerceptionProcessor(PerceptionProcessorConfig config = PerceptionProcessorConfig{});
  ~PerceptionProcessor();
  PerceptionProcessor(const PerceptionProcessor &) = delete;
  PerceptionProcessor & operator=(const PerceptionProcessor &) = delete;

  // Returns true and fills out when a TTL-valid av-perception message was
  // produced.  TTL-expired results are dropped and counted (no stale publish).
  bool process(
    PerceptionFrameResult && frame, const PerceptionPoseInputs & poses,
    int64_t now_ns, PerceptionProcessorOutput & out);

  PerceptionProcessorStats stats() const;
  // Clears tracker / velocity windows / plane state (used on stage restart).
  void reset();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace robot_webrtc::av
