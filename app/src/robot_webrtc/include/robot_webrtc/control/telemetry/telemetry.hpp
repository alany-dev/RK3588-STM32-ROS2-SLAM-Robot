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

#include <cstdint>
#include <string>

#include "robot_webrtc/control/arbiter/control_arbiter.hpp"

namespace robot_webrtc::control
{
// Wire snapshot for the control telemetry topic.  Serialization lives with the
// control domain because it is control policy, not protocol parsing.
struct TelemetrySnapshot
{
  AuthorityMode mode = AuthorityMode::kAuto;
  std::string active_controller_id;
  bool estop_latched = false;
  bool motion_armed = false;
  std::string nav_goal_state = "idle";
  int64_t lease_remaining_ms = 0;
  std::string last_reject_reason;
  std::string last_transition_reason;
  double speed_limit = 0.0;
  double steer_limit = 0.0;
  int64_t last_command_age_ms = 0;
  bool local_override_active = false;
  double control_latency_ms_p95 = 0.0;
  double arbiter_latency_ms_p95 = 0.0;
  // Transport and policy facts an operator needs when a command did nothing:
  // whether the robot is paired with the signalling service at all, how many
  // browsers hold a DataChannel, and whether their identities were verified.
  std::string signaling_state = "idle";
  int data_sessions = 0;
  bool control_sessions_verified = false;
};

// Deterministic field order so telemetry diffs are stable on the wire.
std::string telemetry_json(const TelemetrySnapshot & snapshot);
}  // namespace robot_webrtc::control
