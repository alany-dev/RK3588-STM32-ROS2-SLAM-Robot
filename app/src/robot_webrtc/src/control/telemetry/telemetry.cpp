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
#include "robot_webrtc/control/telemetry/telemetry.hpp"

#include <cstdint>

#include "robot_webrtc/common/json/json_object.hpp"
#include "robot_webrtc/control/arbiter/control_arbiter.hpp"

namespace robot_webrtc::control
{
std::string telemetry_json(const TelemetrySnapshot & snapshot)
{
  common::JsonBuilder builder;
  builder.string("authority_mode", authority_mode_name(snapshot.mode));
  builder.string("active_controller_id", snapshot.active_controller_id);
  builder.boolean("estop_latched", snapshot.estop_latched);
  builder.boolean("motion_armed", snapshot.motion_armed);
  builder.string("nav_goal_state", snapshot.nav_goal_state);
  builder.integer("lease_remaining_ms", static_cast<int64_t>(snapshot.lease_remaining_ms));
  builder.string("last_reject_reason", snapshot.last_reject_reason);
  builder.string("last_transition_reason", snapshot.last_transition_reason);
  builder.number("speed_limit", snapshot.speed_limit);
  builder.number("steer_limit", snapshot.steer_limit);
  builder.integer("last_command_age_ms", static_cast<int64_t>(snapshot.last_command_age_ms));
  builder.boolean("local_override_active", snapshot.local_override_active);
  builder.number("control_latency_ms_p95", snapshot.control_latency_ms_p95);
  builder.number("arbiter_latency_ms_p95", snapshot.arbiter_latency_ms_p95);
  builder.string("signaling_state", snapshot.signaling_state);
  builder.integer("data_sessions", static_cast<int64_t>(snapshot.data_sessions));
  builder.boolean("control_sessions_verified", snapshot.control_sessions_verified);
  return builder.str();
}
}  // namespace robot_webrtc::control
