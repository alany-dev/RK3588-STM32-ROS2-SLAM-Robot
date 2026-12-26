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
#include "robot_webrtc/av/perception/perception_diagnostics.hpp"

#include "robot_webrtc/av/perception/perception_processor.hpp"

#include <iomanip>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace robot_webrtc::av
{
namespace
{
void add(
  std::vector<PerceptionDiagnosticField> & fields, const std::string & key,
  const std::string & value)
{
  fields.push_back(PerceptionDiagnosticField{key, value});
}

std::string format_ms(double value)
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(3) << value;
  return out.str();
}
}  // namespace

std::vector<PerceptionDiagnosticField> perception_diagnostics_fields(
  const PerceptionStageStatus & status, const std::string & fallback_error)
{
  std::vector<PerceptionDiagnosticField> fields;
  const PerceptionStageStats & stats = status.stats;
  auto flag = [](bool value) {return std::string(value ? "true" : "false");};
  add(fields, "perception.enabled", flag(status.enabled));
  add(fields, "perception.running", flag(status.running));
  add(fields, "perception.available", flag(status.available));
  add(
    fields, "perception.error",
    status.error.empty() ? fallback_error : status.error);
  add(fields, "perception.seg.backend", status.seg_backend);
  add(fields, "perception.depth.backend", status.depth_backend);
  add(fields, "perception.seg.model", status.seg_model_path);
  add(fields, "perception.depth.model", status.depth_model_path);
  add(fields, "perception.seg.workers", std::to_string(status.seg_workers));
  add(fields, "perception.depth.workers", std::to_string(status.depth_workers));
  add(fields, "perception.frames_offered", std::to_string(stats.frames_offered));
  add(fields, "perception.inbox_replaced", std::to_string(stats.inbox_replaced));
  add(fields, "perception.retain_failed", std::to_string(stats.retain_failed));
  add(fields, "perception.stride_skipped", std::to_string(stats.stride_skipped));
  add(fields, "perception.ring_full_drops", std::to_string(stats.ring_full_drops));
  add(fields, "perception.window_full_drops", std::to_string(stats.window_full_drops));
  add(fields, "perception.stopped_drops", std::to_string(stats.stopped_drops));
  add(fields, "perception.frames_dispatched", std::to_string(stats.frames_dispatched));
  add(fields, "perception.frames_joined", std::to_string(stats.frames_joined));
  add(fields, "perception.frames_published", std::to_string(stats.frames_published));
  add(fields, "perception.seg_completed", std::to_string(stats.seg_completed));
  add(fields, "perception.seg_failed", std::to_string(stats.seg_failed));
  add(fields, "perception.depth_completed", std::to_string(stats.depth_completed));
  add(fields, "perception.depth_failed", std::to_string(stats.depth_failed));
  add(fields, "perception.seg_timeouts", std::to_string(stats.seg_timeouts));
  add(fields, "perception.depth_timeouts", std::to_string(stats.depth_timeouts));
  add(fields, "perception.join_timeouts", std::to_string(stats.join_timeouts));
  add(fields, "perception.late_results", std::to_string(stats.late_results));
  add(fields, "perception.stale_results", std::to_string(stats.stale_results));
  add(fields, "perception.dropped_on_stop", std::to_string(stats.dropped_on_stop));
  add(fields, "perception.worker_errors", std::to_string(stats.worker_errors));
  add(
    fields, "perception.depth_disabled_frames",
    std::to_string(stats.depth_disabled_frames));
  add(fields, "perception.ring.capacity", std::to_string(stats.ring_capacity));
  add(fields, "perception.ring.in_use", std::to_string(stats.ring_in_use));
  add(
    fields, "perception.ring.peak_in_use",
    std::to_string(stats.ring_peak_in_use));
  add(fields, "perception.in_flight", std::to_string(stats.in_flight));
  add(fields, "perception.in_flight_peak", std::to_string(stats.in_flight_peak));
  add(fields, "perception.degrade.level", std::to_string(stats.degrade_level));
  add(
    fields, "perception.degrade.name",
    degrade_level_name(static_cast<PerceptionDegradeLevel>(stats.degrade_level)));
  add(
    fields, "perception.degrade.escalations",
    std::to_string(stats.degrade_escalations));
  add(
    fields, "perception.degrade.recoveries",
    std::to_string(stats.degrade_recoveries));
  add(fields, "perception.stride", std::to_string(stats.active_stride));
  add(fields, "perception.fps", format_ms(stats.current_fps));
  add(fields, "perception.last_frame_id", std::to_string(stats.last_frame_id));
  add(
    fields, "perception.last_submit_ts_mono_ns",
    std::to_string(stats.last_submit_ts_mono_ns));
  add(
    fields, "perception.last_join_done_ts_mono_ns",
    std::to_string(stats.last_join_done_ts_mono_ns));
  add(
    fields, "perception.last_publish_ts_mono_ns",
    std::to_string(stats.last_publish_ts_mono_ns));
  add(fields, "perception.model_max_ms_p50", format_ms(stats.model_max_ms_p50));
  add(fields, "perception.model_max_ms_p95", format_ms(stats.model_max_ms_p95));
  add(fields, "perception.model_max_ms_p99", format_ms(stats.model_max_ms_p99));
  add(fields, "perception.model_max_ms_max", format_ms(stats.model_max_ms_max));
  add(fields, "perception.join_ms_p50", format_ms(stats.join_ms_p50));
  add(fields, "perception.join_ms_p95", format_ms(stats.join_ms_p95));
  add(fields, "perception.join_ms_p99", format_ms(stats.join_ms_p99));
  add(fields, "perception.join_ms_max", format_ms(stats.join_ms_max));
  add(fields, "perception.system_ms_p50", format_ms(stats.system_ms_p50));
  add(fields, "perception.system_ms_p95", format_ms(stats.system_ms_p95));
  add(fields, "perception.system_ms_p99", format_ms(stats.system_ms_p99));
  add(fields, "perception.system_ms_max", format_ms(stats.system_ms_max));
  add(
    fields, "perception.seg_prepare_ms_p50",
    format_ms(stats.seg_prepare_ms_p50));
  add(
    fields, "perception.seg_prepare_ms_p95",
    format_ms(stats.seg_prepare_ms_p95));
  add(fields, "perception.seg_run_ms_p50", format_ms(stats.seg_run_ms_p50));
  add(fields, "perception.seg_run_ms_p95", format_ms(stats.seg_run_ms_p95));
  add(fields, "perception.seg_run_ms_p99", format_ms(stats.seg_run_ms_p99));
  add(fields, "perception.seg_run_ms_max", format_ms(stats.seg_run_ms_max));
  add(
    fields, "perception.depth_prepare_ms_p50",
    format_ms(stats.depth_prepare_ms_p50));
  add(
    fields, "perception.depth_prepare_ms_p95",
    format_ms(stats.depth_prepare_ms_p95));
  add(fields, "perception.depth_run_ms_p50", format_ms(stats.depth_run_ms_p50));
  add(fields, "perception.depth_run_ms_p95", format_ms(stats.depth_run_ms_p95));
  add(fields, "perception.depth_run_ms_p99", format_ms(stats.depth_run_ms_p99));
  add(fields, "perception.depth_run_ms_max", format_ms(stats.depth_run_ms_max));
  return fields;
}

std::vector<PerceptionDiagnosticField> perception_processor_diagnostics_fields(
  const PerceptionProcessorStats & stats)
{
  std::vector<PerceptionDiagnosticField> fields;
  auto flag = [](bool value) {return std::string(value ? "true" : "false");};
  add(fields, "perception.pipeline.frames_in", std::to_string(stats.frames_in));
  add(fields, "perception.pipeline.frames_published", std::to_string(stats.frames_published));
  add(fields, "perception.pipeline.frames_dropped_ttl", std::to_string(stats.frames_dropped_ttl));
  add(fields, "perception.pipeline.frames_invalid", std::to_string(stats.frames_invalid));
  add(
    fields, "perception.pipeline.serialization_errors",
    std::to_string(stats.serialization_errors));
  add(fields, "perception.pipeline.seg_ok_frames", std::to_string(stats.seg_ok_frames));
  add(fields, "perception.pipeline.seg_decode_failures", std::to_string(stats.seg_decode_failures));
  add(
    fields, "perception.pipeline.depth_decode_failures",
    std::to_string(stats.depth_decode_failures));
  add(fields, "perception.pipeline.depth_valid_frames", std::to_string(stats.depth_valid_frames));
  add(
    fields, "perception.pipeline.depth_missing_frames",
    std::to_string(stats.depth_missing_frames));
  add(
    fields, "perception.pipeline.depth_invalid_frames",
    std::to_string(stats.depth_invalid_frames));
  add(
    fields, "perception.pipeline.depth_recovery_resets",
    std::to_string(stats.depth_recovery_resets));
  add(fields, "perception.pipeline.active_objects", std::to_string(stats.active_objects));
  add(fields, "perception.pipeline.lost_objects", std::to_string(stats.lost_objects));
  add(fields, "perception.pipeline.objects_with_3d", std::to_string(stats.objects_with_3d));
  add(fields, "perception.pipeline.objects_compensated", std::to_string(stats.objects_compensated));
  add(fields, "perception.pipeline.objects_predicted", std::to_string(stats.objects_predicted));
  add(fields, "perception.pipeline.objects_live_draw", std::to_string(stats.objects_live_draw));
  add(fields, "perception.pipeline.objects_omitted", std::to_string(stats.objects_omitted));
  add(fields, "perception.pipeline.objects_truncated", std::to_string(stats.objects_truncated));
  add(fields, "perception.pipeline.messages_degraded", std::to_string(stats.messages_degraded));
  add(
    fields, "perception.pipeline.messages_masks_dropped",
    std::to_string(stats.messages_masks_dropped));
  add(
    fields, "perception.pipeline.messages_objects_dropped",
    std::to_string(stats.messages_objects_dropped));
  add(
    fields, "perception.pipeline.messages_depth_downsampled",
    std::to_string(stats.messages_depth_downsampled));
  add(fields, "perception.pipeline.masks_dropped_total", std::to_string(stats.masks_dropped_total));
  add(
    fields, "perception.pipeline.objects_dropped_total",
    std::to_string(stats.objects_dropped_total));
  add(fields, "perception.pipeline.last_message_bytes", std::to_string(stats.last_message_bytes));
  add(fields, "perception.pipeline.max_message_bytes", std::to_string(stats.max_message_bytes));
  add(fields, "perception.pipeline.last_depth_valid", flag(stats.last_depth_valid));
  add(fields, "perception.pipeline.last_depth_frame_id", std::to_string(stats.last_depth_frame_id));
  add(fields, "perception.pipeline.last_depth_age_ms", format_ms(stats.last_depth_age_ms));
  add(fields, "perception.pipeline.last_comp_mode", stats.last_comp_mode);
  add(fields, "perception.pipeline.last_compensation_ms", format_ms(stats.last_compensation_ms));
  add(fields, "perception.pipeline.publish_ms_p50", format_ms(stats.publish_ms_p50));
  add(fields, "perception.pipeline.publish_ms_p95", format_ms(stats.publish_ms_p95));
  add(fields, "perception.pipeline.publish_ms_p99", format_ms(stats.publish_ms_p99));
  add(fields, "perception.pipeline.publish_ms_max", format_ms(stats.publish_ms_max));
  add(fields, "perception.pipeline.seg_ms_p50", format_ms(stats.seg_ms_p50));
  add(fields, "perception.pipeline.seg_ms_p95", format_ms(stats.seg_ms_p95));
  add(fields, "perception.pipeline.depth_ms_p50", format_ms(stats.depth_ms_p50));
  add(fields, "perception.pipeline.depth_ms_p95", format_ms(stats.depth_ms_p95));
  add(fields, "perception.pipeline.track_ms_p50", format_ms(stats.track_ms_p50));
  add(fields, "perception.pipeline.track_ms_p95", format_ms(stats.track_ms_p95));
  add(fields, "perception.pipeline.plane_ms_p50", format_ms(stats.plane_ms_p50));
  add(fields, "perception.pipeline.plane_ms_p95", format_ms(stats.plane_ms_p95));
  add(fields, "perception.pipeline.target_ms_p50", format_ms(stats.target_ms_p50));
  add(fields, "perception.pipeline.target_ms_p95", format_ms(stats.target_ms_p95));
  add(fields, "perception.pipeline.speed_ms_p50", format_ms(stats.speed_ms_p50));
  add(fields, "perception.pipeline.speed_ms_p95", format_ms(stats.speed_ms_p95));
  add(fields, "perception.pipeline.compensation_ms_p50", format_ms(stats.compensation_ms_p50));
  add(fields, "perception.pipeline.compensation_ms_p95", format_ms(stats.compensation_ms_p95));
  add(fields, "perception.pipeline.codec_ms_p50", format_ms(stats.codec_ms_p50));
  add(fields, "perception.pipeline.codec_ms_p95", format_ms(stats.codec_ms_p95));
  return fields;
}
}  // namespace robot_webrtc::av
