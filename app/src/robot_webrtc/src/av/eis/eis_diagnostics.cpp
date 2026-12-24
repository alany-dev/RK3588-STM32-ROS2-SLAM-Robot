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
#include "robot_webrtc/av/eis/eis_diagnostics.hpp"

#include <iomanip>
#include <sstream>
#include <utility>

namespace robot_webrtc::av
{
namespace
{
void add(
  std::vector<EisDiagnosticField> & fields, const std::string & key,
  const std::string & value)
{
  fields.push_back(EisDiagnosticField{key, value});
}

std::string format_matrix(const float * values, size_t count)
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(6);
  for (size_t i = 0; i < count; ++i) {
    if (i != 0) {
      out << ",";
    }
    out << values[i];
  }
  return out.str();
}

std::string crop_text(const CropRect & crop)
{
  return std::to_string(crop.x) + "," + std::to_string(crop.y) + "," +
         std::to_string(crop.width) + "," + std::to_string(crop.height);
}
}  // namespace

std::vector<EisDiagnosticField> eis_diagnostics_fields(
  const EisStageStatus & status, const EisStageStats & stats,
  const FramePoolStats & output_pool, const std::string & imu_device)
{
  std::vector<EisDiagnosticField> fields;
  std::string missing_fields;
  for (const auto & field : status.calibration_missing_fields) {
    if (!missing_fields.empty()) {
      missing_fields += ",";
    }
    missing_fields += field;
  }
  const char * eis_state = !status.controller.requested ? "disabled" :
    (status.controller.active ? "active" : "bypass");
  add(fields, "eis.requested", status.controller.requested ? "true" : "false");
  add(fields, "eis.active", status.controller.active ? "true" : "false");
  add(fields, "eis.state", eis_state);
  add(fields, "eis.bypass_reason", eis_bypass_reason_name(status.controller.reason));
  add(fields, "eis.last_frame_reason", status.last_frame_reason);
  add(fields, "eis.calibration_loaded", status.calibration_loaded ? "true" : "false");
  add(fields, "eis.calibration_complete", status.calibration_complete ? "true" : "false");
  add(fields, "eis.calibration_version", status.calibration_version);
  add(fields, "eis.calibration_missing_fields", missing_fields);
  add(fields, "eis.calibration_error", status.calibration_error);
  add(fields, "eis.output_ready", status.output_ready ? "true" : "false");
  add(fields, "eis.output_error", status.output_error);
  add(fields, "eis.output_width", std::to_string(status.output_width));
  add(fields, "eis.output_height", std::to_string(status.output_height));
  add(fields, "eis.source_crop", crop_text(status.source_crop));
  add(fields, "eis.lookahead_frames", std::to_string(status.lookahead_frames));
  add(fields, "eis.gpu_enabled", status.gpu_enabled ? "true" : "false");
  add(fields, "eis.gpu_available", status.gpu_available ? "true" : "false");
  add(fields, "eis.gpu_backend", status.gpu_backend);
  add(fields, "eis.gpu_error", status.gpu_error);
  add(fields, "eis.frames_offered", std::to_string(stats.frames_offered));
  add(fields, "eis.frames_processed", std::to_string(stats.frames_processed));
  add(fields, "eis.frames_active", std::to_string(stats.frames_active));
  add(fields, "eis.frames_bypass", std::to_string(stats.frames_bypass));
  add(fields, "eis.transitions_to_active", std::to_string(stats.transitions_to_active));
  add(fields, "eis.transitions_to_bypass", std::to_string(stats.transitions_to_bypass));
  add(fields, "eis.dropped_backpressure", std::to_string(stats.dropped_backpressure));
  add(fields, "eis.dropped_output_pool", std::to_string(stats.dropped_output_pool));
  add(fields, "eis.plan_failures", std::to_string(stats.plan_failures));
  add(fields, "eis.warp_failures", std::to_string(stats.warp_failures));
  add(fields, "eis.gpu_init_attempts", std::to_string(stats.gpu_init_attempts));
  add(fields, "eis.gpu_init_failures", std::to_string(stats.gpu_init_failures));
  add(fields, "eis.calibration_reloads", std::to_string(stats.calibration_reloads));
  add(fields, "eis.over_budget_frames", std::to_string(stats.over_budget_frames));
  std::ostringstream latency;
  latency << std::fixed << std::setprecision(3);
  latency << static_cast<double>(stats.warp_ns_last) / 1'000'000.0;
  add(fields, "eis.warp_ms_last", latency.str());
  latency.str("");
  latency << stats.warp_ms_p50;
  add(fields, "eis.warp_ms_p50", latency.str());
  latency.str("");
  latency << stats.warp_ms_p95;
  add(fields, "eis.warp_ms_p95", latency.str());
  latency.str("");
  latency << static_cast<double>(stats.warp_ns_max) / 1'000'000.0;
  add(fields, "eis.warp_ms_max", latency.str());
  add(fields, "eis.output_pool.free", std::to_string(output_pool.slots_free));
  add(fields, "eis.output_pool.leased", std::to_string(output_pool.slots_leased));
  add(fields, "eis.output_pool.overdue", std::to_string(output_pool.overdue_leases));
  add(
    fields, "eis.output_pool.quarantined",
    std::to_string(output_pool.slots_quarantined));
  add(fields, "imu.device", imu_device);
  add(fields, "imu.available", status.imu.device_open ? "true" : "false");
  add(fields, "imu.healthy", status.imu.healthy ? "true" : "false");
  latency.str("");
  latency << status.imu.rate_hz;
  add(fields, "imu.rate_hz", latency.str());
  add(
    fields, "imu.sample_age_ms",
    std::to_string(status.imu.last_sample_age_ns / 1'000'000LL));
  add(fields, "imu.samples", std::to_string(status.imu.samples));
  add(fields, "imu.errors", std::to_string(status.imu.errors));
  add(fields, "imu.last_error", status.imu.last_error);
  add(
    fields, "imu.alignment",
    "camera_ts = gyro_ts - time_offset_sec (CLOCK_MONOTONIC SOF)");
  return fields;
}

std::vector<EisDiagnosticField> eis_frame_diagnostics_fields(const FrameMeta & meta)
{
  std::vector<EisDiagnosticField> fields;
  if (!meta.eis.valid) {
    return fields;
  }
  add(fields, "frame.eis_k_stab", format_matrix(meta.eis.k_stab, 9));
  add(fields, "frame.eis_virtual_rotation", format_matrix(meta.eis.virtual_rotation, 9));
  add(fields, "frame.eis_matrix", format_matrix(meta.eis.matrix, 9));
  add(fields, "frame.eis_source_crop", crop_text(meta.eis.source_crop));
  add(fields, "frame.eis_lookahead_frames", std::to_string(meta.eis.lookahead_frames));
  add(fields, "frame.eis_warp_rows", std::to_string(meta.eis.warp_rows));
  add(fields, "frame.eis_calibration_version", meta.eis.calibration_version);
  add(
    fields, "frame.eis_imu_time_offset_sec",
    std::to_string(meta.eis.imu_time_offset_sec));
  std::ostringstream rate;
  rate << std::fixed << std::setprecision(3) << meta.eis.imu_rate_hz;
  add(fields, "frame.eis_imu_rate_hz", rate.str());
  add(
    fields, "frame.eis_imu_sample_ts_mono_ns",
    std::to_string(meta.eis.imu_sample_ts_mono_ns));
  return fields;
}
}  // namespace robot_webrtc::av
