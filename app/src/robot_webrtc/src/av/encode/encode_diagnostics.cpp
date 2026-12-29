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
#include "robot_webrtc/av/encode/encode_diagnostics.hpp"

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
  std::vector<EncodeDiagnosticField> & fields, const std::string & key,
  const std::string & value)
{
  fields.push_back(EncodeDiagnosticField{key, value});
}

std::string format_ms(double value)
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(3) << value;
  return out.str();
}
}  // namespace

std::vector<EncodeDiagnosticField> encode_diagnostics_fields(
  const EncodeStageStatus & status, const std::string & fallback_error)
{
  std::vector<EncodeDiagnosticField> fields;
  const EncodeStageStats & stats = status.stats;
  add(fields, "encode.enabled", status.enabled ? "true" : "false");
  add(fields, "encode.running", status.running ? "true" : "false");
  add(fields, "encode.available", status.available ? "true" : "false");
  add(fields, "encode.encoder", status.encoder_name);
  add(
    fields, "encode.error",
    status.error.empty() ? fallback_error : status.error);
  add(fields, "encode.fallback_active", status.fallback_active ? "true" : "false");
  add(fields, "encode.manual_hold", status.manual_hold ? "true" : "false");
  add(fields, "encode.primary_error", status.primary_error);
  add(
    fields, "encode.software_profile_index",
    std::to_string(status.software_profile_index));
  add(
    fields, "encode.fallback_switches",
    std::to_string(status.fallback_switches));
  add(
    fields, "encode.primary_recoveries",
    std::to_string(status.primary_recoveries));
  add(
    fields, "encode.primary_probe_successes",
    std::to_string(status.primary_probe_successes));
  add(
    fields, "encode.primary_probe_failures",
    std::to_string(status.primary_probe_failures));
  add(
    fields, "encode.scaler_hardware_active",
    status.scaler_hardware_active ? "true" : "false");
  add(
    fields, "encode.scaler_fallback",
    status.scaler_fallback ? "true" : "false");
  add(
    fields, "encode.scaler_manual_hold",
    status.scaler_manual_hold ? "true" : "false");
  add(fields, "encode.scaler_error", status.scaler_error);
  add(fields, "encode.width", std::to_string(status.width));
  add(fields, "encode.height", std::to_string(status.height));
  add(fields, "encode.fps", std::to_string(status.config.fps));
  add(fields, "encode.bitrate_bps", std::to_string(status.config.bitrate_bps));
  add(
    fields, "encode.gop_frames",
    std::to_string(status.config.resolved_gop_frames()));
  add(fields, "encode.level", std::to_string(status.config.level));
  add(fields, "encode.frames_offered", std::to_string(stats.frames_offered));
  add(
    fields, "encode.frames_submitted",
    std::to_string(stats.frames_submitted));
  add(fields, "encode.frames_encoded", std::to_string(stats.frames_encoded));
  add(
    fields, "encode.frames_dropped_input",
    std::to_string(stats.frames_dropped_input));
  add(
    fields, "encode.frames_dropped_on_stop",
    std::to_string(stats.frames_dropped_on_stop));
  add(fields, "encode.put_failures", std::to_string(stats.put_failures));
  add(fields, "encode.access_units", std::to_string(stats.access_units));
  add(fields, "encode.keyframes", std::to_string(stats.keyframes));
  add(fields, "encode.bytes_out", std::to_string(stats.bytes_out));
  add(
    fields, "encode.keyframe_requests",
    std::to_string(stats.keyframe_requests));
  add(
    fields, "encode.idr_requests_applied",
    std::to_string(stats.idr_requests_applied));
  add(fields, "encode.reconfigures", std::to_string(stats.reconfigures));
  add(fields, "encode.latency_ms_last", format_ms(stats.latency_ms_last));
  add(fields, "encode.latency_ms_p50", format_ms(stats.latency_ms_p50));
  add(fields, "encode.latency_ms_p95", format_ms(stats.latency_ms_p95));
  add(fields, "encode.latency_ms_max", format_ms(stats.latency_ms_max));
  add(
    fields, "encode.input_queue_depth",
    std::to_string(stats.input_queue_depth));
  add(
    fields, "encode.input_queue_max_depth",
    std::to_string(stats.input_queue_max_depth));
  add(
    fields, "encode.pending_submit_depth",
    std::to_string(stats.pending_submit_depth));
  add(
    fields, "encode.encoder_in_flight",
    std::to_string(stats.encoder_in_flight));
  add(
    fields, "encode.encoder_packets",
    std::to_string(status.encoder.packets));
  add(
    fields, "encode.encoder_buffers_imported",
    std::to_string(status.encoder.buffers_imported));
  add(
    fields, "encode.encoder_buffers_copied",
    std::to_string(status.encoder.buffers_copied));
  add(
    fields, "encode.last_frame_id",
    std::to_string(stats.last_frame_id));
  add(
    fields, "encode.last_keyframe",
    stats.last_keyframe ? "true" : "false");
  add(
    fields, "encode.last_done_ts_mono_ns",
    std::to_string(stats.last_done_ts_mono_ns));
  for (const auto & output : stats.outputs) {
    const std::string prefix = "encode.output." + output.name + ".";
    add(fields, prefix + "depth_frames", std::to_string(output.queue.queued_frames));
    add(fields, prefix + "depth_bytes", std::to_string(output.queue.queued_bytes));
    add(
      fields, prefix + "max_depth_frames",
      std::to_string(output.queue.max_depth_frames));
    add(
      fields, prefix + "max_depth_bytes",
      std::to_string(output.queue.max_depth_bytes));
    add(
      fields, prefix + "dropped_non_keyframes",
      std::to_string(output.queue.dropped_non_keyframes));
    add(
      fields, prefix + "dropped_keyframes",
      std::to_string(output.queue.dropped_keyframes));
    add(
      fields, prefix + "dropped_incoming",
      std::to_string(output.queue.dropped_incoming));
    add(
      fields, prefix + "keyframe_requests",
      std::to_string(output.queue.keyframe_requests));
    add(fields, prefix + "pushed", std::to_string(output.queue.pushed));
    add(fields, prefix + "popped", std::to_string(output.queue.popped));
    add(
      fields, prefix + "skipped_before_keyframe",
      std::to_string(output.skipped_before_keyframe));
  }
  return fields;
}
}  // namespace robot_webrtc::av
