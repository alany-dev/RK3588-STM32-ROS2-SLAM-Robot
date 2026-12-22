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

#include "robot_webrtc/control_protocol.hpp"

#include <algorithm>
#include <cmath>

#include "robot_webrtc/json_object.hpp"

namespace robot_webrtc
{
const char * control_event_name(ControlEventType type)
{
  switch (type) {
    case ControlEventType::kAuth: return "auth";
    case ControlEventType::kTakeover: return "takeover_request";
    case ControlEventType::kRelease: return "release_request";
    case ControlEventType::kRecover: return "recover_request";
    case ControlEventType::kEstop: return "estop_request";
    case ControlEventType::kRearm: return "rearm_request";
    case ControlEventType::kForceRelease: return "force_release_request";
    case ControlEventType::kStatus: return "status_request";
    case ControlEventType::kUnknown: return "unknown";
  }
  return "unknown";
}

namespace
{
ControlEventType event_type_from_name(const std::string & name)
{
  if (name == "auth") {return ControlEventType::kAuth;}
  if (name == "takeover_request") {return ControlEventType::kTakeover;}
  if (name == "release_request") {return ControlEventType::kRelease;}
  if (name == "recover_request") {return ControlEventType::kRecover;}
  if (name == "estop_request") {return ControlEventType::kEstop;}
  if (name == "rearm_request") {return ControlEventType::kRearm;}
  if (name == "force_release_request") {return ControlEventType::kForceRelease;}
  if (name == "status_request") {return ControlEventType::kStatus;}
  return ControlEventType::kUnknown;
}

ControlParseResult fail(const std::string & code, const std::string & detail)
{
  ControlParseResult result;
  result.ok = false;
  result.error_code = code;
  result.detail = detail;
  return result;
}

bool read_string(const JsonObject & object, const std::string & key, std::string & out)
{
  JsonValue value;
  if (!object.get(key, value) || !value.is_string()) {
    return false;
  }
  out = value.text;
  return true;
}
}  // namespace

ControlParseResult parse_control_event(const char * data, size_t size)
{
  JsonObject object;
  std::string error;
  if (!object.parse(data, size, error)) {
    return fail(kErrInvalidMessage, error);
  }
  std::string type_name;
  if (!read_string(object, "type", type_name)) {
    return fail(kErrInvalidMessage, "missing type");
  }
  ControlParseResult result;
  result.event.type = event_type_from_name(type_name);
  if (result.event.type == ControlEventType::kUnknown) {
    return fail(kErrInvalidMessage, "unknown type " + type_name);
  }
  // session_id is common to every event and is required; request_id is required
  // only where a reply has to be paired with its request (auth has no answer).
  read_string(object, "request_id", result.event.request_id);
  read_string(object, "session_id", result.event.session_id);

  switch (result.event.type) {
    case ControlEventType::kAuth: {
        // The browser hands over the session JWT it received from the
        // signalling service, either flat or as {v, p} where `p` is the JWT.
        // The token stays optional here: a robot configured with
        // allow_unverified_sessions accepts an unauthenticated `auth` whose
        // role is decided by the session manager, and a robot with a JWT secret
        // answers `unauthorized`. Rejecting the frame as malformed would deny
        // both owners their own error, so only a present-but-wrong token fails.
        if (!read_string(object, "session_token", result.event.session_token)) {
          JsonValue token;
          JsonValue nested;
          if (object.get("token", token) && json_object_field(token, "p", nested)) {
            if (!nested.is_string()) {
              return fail(kErrInvalidMessage, "token.p must be a string");
            }
            result.event.session_token = nested.text;
          }
        }
        break;
      }
    case ControlEventType::kRecover: {
        if (!read_string(object, "target", result.event.target)) {
          return fail(kErrInvalidMessage, "missing target");
        }
        if (result.event.target != "auto" && result.event.target != "remote") {
          return fail(kErrInvalidMessage, "invalid target " + result.event.target);
        }
        break;
      }
    case ControlEventType::kEstop: {
        read_string(object, "reason", result.event.target);
        break;
      }
    case ControlEventType::kTakeover: {
        JsonValue force;
        if (object.get("force", force)) {
          if (!force.is_bool()) {
            return fail(kErrInvalidMessage, "force must be a boolean");
          }
          result.event.force = force.boolean;
        }
        break;
      }
    default:
      break;
  }
  if (result.event.session_id.empty()) {
    return fail(kErrInvalidMessage, "missing session_id");
  }
  if (result.event.request_id.empty() && result.event.type != ControlEventType::kAuth) {
    return fail(kErrInvalidMessage, "missing request_id");
  }
  result.ok = true;
  return result;
}

Role role_from_name(const std::string & name)
{
  if (name == "viewer") {return Role::kViewer;}
  if (name == "operator") {return Role::kOperator;}
  if (name == "admin") {return Role::kAdmin;}
  return Role::kNone;
}

const char * role_name(Role role)
{
  switch (role) {
    case Role::kViewer: return "viewer";
    case Role::kOperator: return "operator";
    case Role::kAdmin: return "admin";
    case Role::kNone: return "none";
  }
  return "none";
}

bool role_allows(Role role, ControlEventType type)
{
  switch (type) {
    case ControlEventType::kStatus:
      // Every authenticated session may read the control state.
      return role != Role::kNone;
    case ControlEventType::kForceRelease:
      return role == Role::kAdmin;
    case ControlEventType::kTakeover:
    case ControlEventType::kRelease:
    case ControlEventType::kRecover:
    case ControlEventType::kEstop:
    case ControlEventType::kRearm:
      return role == Role::kOperator || role == Role::kAdmin;
    case ControlEventType::kAuth:
      return true;
    case ControlEventType::kUnknown:
      return false;
  }
  return false;
}

std::string Reply::to_json() const
{
  JsonBuilder builder;
  builder.string("type", type);
  builder.string("request_id", request_id);
  builder.string("session_id", session_id);
  // Every reply answers whether it was accepted; a browser that reads only
  // `accepted` must never see an answer that omits it.
  builder.boolean("accepted", accepted);
  if (!reason.empty()) {
    builder.string("reason", reason);
  }
  if (!authority_mode.empty()) {
    builder.string("authority_mode", authority_mode);
  }
  if (has_token) {
    builder.integer("control_token", static_cast<int64_t>(control_token));
  }
  if (lease_ms > 0) {
    builder.integer("lease_ms", static_cast<int64_t>(lease_ms));
  }
  if (!detail.empty()) {
    builder.string("detail", detail);
  }
  return builder.str();
}

Reply make_error_reply(
  const ControlEvent & event, const std::string & code,
  const std::string & detail)
{
  Reply reply;
  switch (event.type) {
    case ControlEventType::kTakeover: reply.type = "takeover_result"; break;
    case ControlEventType::kRelease: reply.type = "release_result"; break;
    case ControlEventType::kRecover: reply.type = "recover_result"; break;
    case ControlEventType::kEstop: reply.type = "estop_result"; break;
    case ControlEventType::kRearm: reply.type = "rearm_result"; break;
    case ControlEventType::kForceRelease: reply.type = "force_release_result"; break;
    case ControlEventType::kStatus: reply.type = "status_result"; break;
    case ControlEventType::kAuth: reply.type = "auth_result"; break;
    case ControlEventType::kUnknown: reply.type = "error"; break;
  }
  reply.request_id = event.request_id;
  reply.session_id = event.session_id;
  reply.has_accepted = true;
  reply.accepted = false;
  reply.reason = code;
  reply.detail = detail;
  return reply;
}

LatencyStats::LatencyStats(size_t window)
: window_(window == 0 ? 1 : window)
{
}

void LatencyStats::add(double milliseconds)
{
  samples_.push_back(milliseconds);
  while (samples_.size() > window_) {
    samples_.pop_front();
  }
}

double LatencyStats::percentile(double fraction) const
{
  if (samples_.empty()) {
    return 0.0;
  }
  std::vector<double> sorted(samples_.begin(), samples_.end());
  std::sort(sorted.begin(), sorted.end());
  const double clamped = std::clamp(fraction, 0.0, 1.0);
  size_t index = static_cast<size_t>(std::ceil(clamped * static_cast<double>(sorted.size())));
  if (index == 0) {
    index = 1;
  }
  if (index > sorted.size()) {
    index = sorted.size();
  }
  return sorted[index - 1];
}

double LatencyStats::max() const
{
  if (samples_.empty()) {
    return 0.0;
  }
  return *std::max_element(samples_.begin(), samples_.end());
}

void LatencyStats::clear()
{
  samples_.clear();
}

std::string telemetry_json(const TelemetrySnapshot & snapshot)
{
  JsonBuilder builder;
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
}  // namespace robot_webrtc
