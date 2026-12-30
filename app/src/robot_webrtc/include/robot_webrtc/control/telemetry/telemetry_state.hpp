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
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

// Wire model for the Data node's 10 Hz `telemetry-state` DataChannel
// (schema defined by .scratch/robot-webrtc/issues/15-telemetry-web.md §2 and
// the ticket 14 acceptance criteria).  Everything in this file is pure data
// and JSON serialization: no ROS types, no transport types.
namespace robot_webrtc::control
{
constexpr int kTelemetryStateSchemaVersion = 2;
constexpr size_t kTelemetryStateMaxBytes = 16 * 1024;

struct TelemetryPose
{
  std::string frame_id = "map";
  double x = 0.0;
  double y = 0.0;
  double yaw_rad = 0.0;
  double vx_mps = 0.0;
  double wz_radps = 0.0;
};

struct TelemetryPoint
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct TelemetryNav
{
  std::string state = "idle";
  std::string goal_id;
  std::string source;
  double goal_distance_m = 0.0;
  bool has_goal = false;
  TelemetryPoint goal;
  std::vector<TelemetryPoint> waypoints;
  int current_index = -1;
  std::vector<TelemetryPoint> path;
  std::vector<TelemetryPoint> footprint;
  uint64_t global_map_version = 0;
  uint64_t local_map_version = 0;
};

struct TelemetryJoint
{
  std::string name;
  double position = 0.0;
};

struct TelemetryVehicle
{
  double speed_mps = 0.0;
  double battery_percent = 0.0;
  double voltage_v = 0.0;
  bool charging = false;
  double wheel_speeds_mps[2] = {0.0, 0.0};
  double steer_rad = 0.0;
  std::vector<TelemetryJoint> joints;
  int diagnostics_level = 0;
  std::string diagnostics_summary;
  bool estop_latched = false;
  bool motion_armed = false;
  std::string authority_mode = "AUTO";
  std::string active_controller_id;
  int64_t lease_remaining_ms = 0;
  std::string last_reject_reason;
  std::string last_transition_reason;
  double speed_limit_mps = 0.0;
  double steer_limit_rad = 0.0;
  bool local_override_active = false;
  double control_latency_p95_ms = 0.0;
  double arbiter_latency_p95_ms = 0.0;
};

struct TelemetryServices
{
  std::string av = "unknown";
  std::string data = "ok";
  std::string rkaiq = "unknown";
  std::string can0 = "unknown";
  std::string audio = "unknown";
  std::string encoder = "unknown";
  std::string npu = "unknown";
  // Ticket 22 per-stage status (ok|degraded|disabled).
  std::string capture = "unknown";
  std::string isp = "unknown";
  std::string rga = "unknown";
  std::string eis = "unknown";
  std::string mpp = "unknown";
  std::string rknn = "unknown";
  std::string webrtc = "unknown";
};

struct TelemetryDegradedReason
{
  std::string reason;
  std::string service;
  int64_t since_ts = 0;
  std::string last_error;
  std::string recovery_action;
  bool manual_hold = false;
};

struct TelemetryHealth
{
  double cpu_avg_percent = 0.0;
  std::vector<double> cpu_per_core;
  double npu_util_percent = 0.0;
  double npu_freq_mhz = 0.0;
  double memory_used_mb = 0.0;
  double memory_total_mb = 0.0;
  std::vector<double> temperature_c;
  double network_rx_bps = 0.0;
  double network_tx_bps = 0.0;
  double network_rtt_ms = 0.0;
  TelemetryServices services;
  std::string calibration_version = "uncalibrated";
  double uptime_s = 0.0;
};

struct TelemetryAudio
{
  bool ptt_active = false;
  bool speaker_muted = false;
  bool mic_muted = false;
  double volume = 1.0;
  bool degraded = false;
};

struct TelemetryState
{
  uint64_t seq = 0;
  int64_t ts_mono_ms = 0;
  int64_t ts_epoch_ms = 0;
  std::string session_role;
  std::vector<TelemetryDegradedReason> degraded_reasons;
  TelemetryPose pose;
  TelemetryNav nav;
  TelemetryVehicle vehicle;
  TelemetryHealth health;
  TelemetryAudio audio;
  // Slow-varying health is embedded only when due (1 Hz) or on a session's
  // first snapshot; this flag selects whether the object is on the wire.
  bool has_health = false;
};

struct TelemetryStreamConfig
{
  int64_t health_period_ns = 1'000'000'000;
  size_t max_state_bytes = kTelemetryStateMaxBytes;
};

// Owns the monotonic sequence counter and the 1 Hz health gate.  The node
// calls begin_tick() at 10 Hz and render() once per authenticated session so
// every session sees the same seq stream but its own role.
class TelemetryStream
{
public:
  explicit TelemetryStream(TelemetryStreamConfig config = TelemetryStreamConfig());

  void begin_tick(int64_t mono_ns, int64_t epoch_ns);
  bool health_due(int64_t mono_ns) const;
  void mark_health_sent(int64_t mono_ns);

  uint64_t seq() const {return seq_;}
  TelemetryState & state() {return state_;}
  const TelemetryState & state() const {return state_;}

  std::string render(const std::string & role, bool include_health) const;

private:
  TelemetryStreamConfig config_;
  TelemetryState state_;
  uint64_t seq_ = 0;
  int64_t last_health_ns_ = 0;
  bool health_sent_ = false;
};

// Deterministic field order and the <=16 KB cap.  Oversized paths/waypoints/
// footprint/joints/strings are degraded in a fixed order and the message is
// marked with `truncated:true` and a `state_truncated` degraded reason.
std::string telemetry_state_json(
  const TelemetryState & state, size_t max_bytes = kTelemetryStateMaxBytes);
}  // namespace robot_webrtc::control
