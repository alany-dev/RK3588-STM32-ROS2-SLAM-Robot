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
#include "robot_webrtc/control/telemetry/telemetry_state.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>


#include "robot_webrtc/common/json/json_object.hpp"

namespace robot_webrtc::control
{
using common::JsonBuilder;

namespace
{
struct Limits
{
  size_t max_path = 512;
  size_t max_waypoints = 64;
  size_t max_footprint = 32;
  size_t max_joints = 16;
  size_t max_cores = 16;
  size_t max_temps = 16;
  size_t max_degraded = 16;
  size_t max_string = 256;
  bool truncated = false;
};

double finite_or_zero(double value)
{
  return std::isfinite(value) ? value : 0.0;
}

std::string format_number(double value)
{
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.4f", finite_or_zero(value));
  return std::string(buffer);
}

std::string truncate_utf8(const std::string & value, size_t max_len)
{
  if (value.size() <= max_len) {
    return value;
  }
  size_t length = max_len;
  // Never split a UTF-8 sequence in the middle: back up over continuation
  // bytes so the result is still valid UTF-8 for the browser JSON parser.
  while (length > 0 &&
    (static_cast<unsigned char>(value[length]) & 0xC0U) == 0x80U)
  {
    --length;
  }
  return value.substr(0, length);
}

std::string point_json(const TelemetryPoint & point, bool include_yaw)
{
  JsonBuilder builder;
  builder.number("x", point.x);
  builder.number("y", point.y);
  if (include_yaw) {
    builder.number("yaw", point.yaw);
  }
  return builder.str();
}

std::string points_json(
  const std::vector<TelemetryPoint> & points, size_t max_count, bool include_yaw)
{
  std::string out = "[";
  const size_t count = std::min(points.size(), max_count);
  for (size_t i = 0; i < count; ++i) {
    if (i > 0) {
      out.push_back(',');
    }
    out += point_json(points[i], include_yaw);
  }
  out.push_back(']');
  return out;
}

std::string numbers_json(const std::vector<double> & values, size_t max_count)
{
  std::string out = "[";
  const size_t count = std::min(values.size(), max_count);
  for (size_t i = 0; i < count; ++i) {
    if (i > 0) {
      out.push_back(',');
    }
    out += format_number(values[i]);
  }
  out.push_back(']');
  return out;
}

std::string degraded_reason_json(
  const TelemetryDegradedReason & reason, const Limits & limits)
{
  JsonBuilder builder;
  builder.string("reason", truncate_utf8(reason.reason, limits.max_string));
  builder.string("code", truncate_utf8(reason.reason, limits.max_string));
  builder.string("service", truncate_utf8(reason.service, limits.max_string));
  builder.integer("since_ts", static_cast<int64_t>(reason.since_ts));
  builder.string("last_error", truncate_utf8(reason.last_error, limits.max_string));
  builder.string(
    "recovery_action", truncate_utf8(reason.recovery_action, limits.max_string));
  builder.boolean("manual_hold", reason.manual_hold);
  return builder.str();
}

std::string degraded_reasons_json(
  const std::vector<TelemetryDegradedReason> & reasons, const Limits & limits)
{
  std::string out = "[";
  const size_t count = std::min(reasons.size(), limits.max_degraded);
  for (size_t i = 0; i < count; ++i) {
    if (i > 0) {
      out.push_back(',');
    }
    out += degraded_reason_json(reasons[i], limits);
  }
  out.push_back(']');
  return out;
}

std::string pose_json(const TelemetryPose & pose, const Limits & limits)
{
  JsonBuilder builder;
  builder.string("frame_id", truncate_utf8(pose.frame_id, limits.max_string));
  builder.number("x", pose.x);
  builder.number("y", pose.y);
  builder.number("yaw_rad", pose.yaw_rad);
  builder.number("vx_mps", pose.vx_mps);
  builder.number("wz_radps", pose.wz_radps);
  return builder.str();
}

std::string nav_json(const TelemetryNav & nav, const Limits & limits)
{
  JsonBuilder builder;
  builder.string("state", truncate_utf8(nav.state, limits.max_string));
  builder.string("goal_id", truncate_utf8(nav.goal_id, limits.max_string));
  builder.string("source", truncate_utf8(nav.source, limits.max_string));
  builder.number("goal_distance_m", nav.goal_distance_m);
  TelemetryPoint goal = nav.goal;
  if (!nav.has_goal) {
    goal = TelemetryPoint{};
  }
  builder.raw("goal", point_json(goal, true));
  builder.raw("waypoints", points_json(nav.waypoints, limits.max_waypoints, true));
  builder.integer("current_index", static_cast<int64_t>(nav.current_index));
  builder.raw("path", points_json(nav.path, limits.max_path, false));
  builder.raw("footprint", points_json(nav.footprint, limits.max_footprint, false));
  builder.integer("global_map_version", static_cast<int64_t>(nav.global_map_version));
  builder.integer("local_map_version", static_cast<int64_t>(nav.local_map_version));
  return builder.str();
}

std::string joints_json(const std::vector<TelemetryJoint> & joints, const Limits & limits)
{
  std::string out = "[";
  const size_t count = std::min(joints.size(), limits.max_joints);
  for (size_t i = 0; i < count; ++i) {
    if (i > 0) {
      out.push_back(',');
    }
    JsonBuilder builder;
    builder.string("name", truncate_utf8(joints[i].name, limits.max_string));
    builder.number("position", joints[i].position);
    out += builder.str();
  }
  out.push_back(']');
  return out;
}

std::string vehicle_json(const TelemetryVehicle & vehicle, const Limits & limits)
{
  JsonBuilder builder;
  builder.number("speed_mps", vehicle.speed_mps);
  builder.number("battery_percent", vehicle.battery_percent);
  builder.number("voltage_v", vehicle.voltage_v);
  builder.boolean("charging", vehicle.charging);
  builder.raw(
    "wheel_speeds_mps",
    "[" + format_number(vehicle.wheel_speeds_mps[0]) + "," +
    format_number(vehicle.wheel_speeds_mps[1]) + "]");
  builder.number("steer_rad", vehicle.steer_rad);
  builder.raw("joints", joints_json(vehicle.joints, limits));
  {
    JsonBuilder diagnostics;
    diagnostics.integer("level", static_cast<int64_t>(vehicle.diagnostics_level));
    diagnostics.string(
      "summary", truncate_utf8(vehicle.diagnostics_summary, limits.max_string));
    builder.raw("diagnostics", diagnostics.str());
  }
  builder.boolean("estop_latched", vehicle.estop_latched);
  builder.boolean("motion_armed", vehicle.motion_armed);
  builder.string(
    "authority_mode", truncate_utf8(vehicle.authority_mode, limits.max_string));
  builder.string(
    "active_controller_id",
    truncate_utf8(vehicle.active_controller_id, limits.max_string));
  builder.integer(
    "lease_remaining_ms", static_cast<int64_t>(vehicle.lease_remaining_ms));
  builder.string(
    "last_reject_reason", truncate_utf8(vehicle.last_reject_reason, limits.max_string));
  builder.string(
    "last_transition_reason",
    truncate_utf8(vehicle.last_transition_reason, limits.max_string));
  builder.number("speed_limit_mps", vehicle.speed_limit_mps);
  builder.number("steer_limit_rad", vehicle.steer_limit_rad);
  builder.boolean("local_override_active", vehicle.local_override_active);
  builder.number("control_latency_p95_ms", vehicle.control_latency_p95_ms);
  builder.number("arbiter_latency_p95_ms", vehicle.arbiter_latency_p95_ms);
  return builder.str();
}

std::string health_json(const TelemetryHealth & health, const Limits & limits)
{
  JsonBuilder builder;
  {
    JsonBuilder cpu;
    cpu.number("avg_percent", health.cpu_avg_percent);
    cpu.raw("per_core", numbers_json(health.cpu_per_core, limits.max_cores));
    builder.raw("cpu", cpu.str());
  }
  {
    JsonBuilder npu;
    npu.number("util_percent", health.npu_util_percent);
    npu.number("freq_mhz", health.npu_freq_mhz);
    builder.raw("npu", npu.str());
  }
  {
    JsonBuilder memory;
    memory.number("used_mb", health.memory_used_mb);
    memory.number("total_mb", health.memory_total_mb);
    builder.raw("memory", memory.str());
  }
  builder.raw("temperature_c", numbers_json(health.temperature_c, limits.max_temps));
  {
    JsonBuilder network;
    network.number("rx_bps", health.network_rx_bps);
    network.number("tx_bps", health.network_tx_bps);
    network.number("rtt_ms", health.network_rtt_ms);
    builder.raw("network", network.str());
  }
  {
    JsonBuilder services;
    services.string("av", health.services.av);
    services.string("data", health.services.data);
    services.string("rkaiq", health.services.rkaiq);
    services.string("can0", health.services.can0);
    services.string("audio", health.services.audio);
    services.string("encoder", health.services.encoder);
    services.string("npu", health.services.npu);
    services.string("capture", health.services.capture);
    services.string("isp", health.services.isp);
    services.string("rga", health.services.rga);
    services.string("eis", health.services.eis);
    services.string("mpp", health.services.mpp);
    services.string("rknn", health.services.rknn);
    services.string("webrtc", health.services.webrtc);
    builder.raw("services", services.str());
  }
  builder.string(
    "calibration_version",
    truncate_utf8(health.calibration_version, limits.max_string));
  builder.number("uptime_s", health.uptime_s);
  return builder.str();
}

std::string audio_json(const TelemetryAudio & audio)
{
  JsonBuilder builder;
  builder.boolean("ptt_active", audio.ptt_active);
  builder.boolean("speaker_muted", audio.speaker_muted);
  builder.boolean("mic_muted", audio.mic_muted);
  builder.number("volume", audio.volume);
  builder.boolean("degraded", audio.degraded);
  return builder.str();
}

std::string build_state_json(const TelemetryState & state, const Limits & limits)
{
  JsonBuilder builder;
  builder.integer("schema_version", kTelemetryStateSchemaVersion);
  builder.integer("seq", static_cast<int64_t>(state.seq));
  builder.integer("ts_mono_ms", state.ts_mono_ms);
  builder.integer("ts_epoch_ms", state.ts_epoch_ms);
  builder.string(
    "session_role", truncate_utf8(state.session_role, limits.max_string));
  builder.raw(
    "degraded_reason", degraded_reasons_json(state.degraded_reasons, limits));
  builder.raw("pose", pose_json(state.pose, limits));
  builder.raw("nav", nav_json(state.nav, limits));
  builder.raw("vehicle", vehicle_json(state.vehicle, limits));
  if (state.has_health) {
    builder.raw("health", health_json(state.health, limits));
  }
  builder.raw("audio", audio_json(state.audio));
  if (limits.truncated) {
    builder.boolean("truncated", true);
  }
  return builder.str();
}

void halve_limits(Limits & limits)
{
  limits.max_path /= 2;
  limits.max_waypoints /= 2;
  limits.max_footprint /= 2;
  limits.max_joints /= 2;
  limits.max_cores /= 2;
  limits.max_temps /= 2;
  limits.max_degraded /= 2;
  limits.max_string = limits.max_string > 16 ? limits.max_string / 2 : 0;
}
}  // namespace

TelemetryStream::TelemetryStream(TelemetryStreamConfig config)
: config_(config)
{
  if (config_.health_period_ns <= 0) {
    config_.health_period_ns = 1'000'000'000;
  }
  if (config_.max_state_bytes == 0) {
    config_.max_state_bytes = kTelemetryStateMaxBytes;
  }
}

void TelemetryStream::begin_tick(int64_t mono_ns, int64_t epoch_ns)
{
  ++seq_;
  state_.seq = seq_;
  state_.ts_mono_ms = mono_ns / 1'000'000;
  state_.ts_epoch_ms = epoch_ns / 1'000'000;
}

bool TelemetryStream::health_due(int64_t mono_ns) const
{
  if (!health_sent_) {
    return true;
  }
  return mono_ns - last_health_ns_ >= config_.health_period_ns;
}

void TelemetryStream::mark_health_sent(int64_t mono_ns)
{
  health_sent_ = true;
  last_health_ns_ = mono_ns;
}

std::string TelemetryStream::render(const std::string & role, bool include_health) const
{
  TelemetryState snapshot = state_;
  snapshot.session_role = role;
  snapshot.has_health = include_health;
  return telemetry_state_json(snapshot, config_.max_state_bytes);
}

std::string telemetry_state_json(const TelemetryState & state, size_t max_bytes)
{
  const size_t limit = max_bytes < 256 ? 256 : max_bytes;
  TelemetryState snapshot = state;
  Limits limits;
  std::string json = build_state_json(snapshot, limits);
  if (json.size() > limit) {
    limits.truncated = true;
    bool has_truncated = false;
    for (const auto & reason : snapshot.degraded_reasons) {
      if (reason.reason == "state_truncated") {
        has_truncated = true;
        break;
      }
    }
    if (!has_truncated) {
      TelemetryDegradedReason truncated;
      truncated.reason = "state_truncated";
      truncated.service = "data";
      truncated.since_ts = snapshot.ts_epoch_ms;
      truncated.last_error = "telemetry state exceeded byte budget";
      truncated.recovery_action = "reduce payload";
      snapshot.degraded_reasons.push_back(std::move(truncated));
    }
    for (int attempt = 0; attempt < 12 && json.size() > limit; ++attempt) {
      halve_limits(limits);
      json = build_state_json(snapshot, limits);
    }
    if (json.size() > limit) {
      limits.max_path = 0;
      limits.max_waypoints = 0;
      limits.max_footprint = 0;
      limits.max_joints = 0;
      limits.max_cores = 0;
      limits.max_temps = 0;
      limits.max_degraded = 0;
      limits.max_string = 0;
      json = build_state_json(snapshot, limits);
    }
  }
  return json;
}
}  // namespace robot_webrtc::control
