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
#include <deque>
#include <string>
#include <vector>

#include "robot_webrtc/control_arbiter.hpp"

// Wire types for the reliable/ordered `control` DataChannel defined by
// `.scratch/robot-webrtc/issues/13-control-protocol.md` §3.  Everything here
// is pure: parsing one JSON text message in, one typed event or rejection out.
namespace robot_webrtc
{
using SessionId = std::string;

enum class ControlEventType
{
  kAuth,
  kTakeover,
  kRelease,
  kRecover,
  kEstop,
  kRearm,
  kForceRelease,
  kStatus,
  kUnknown,
};

const char * control_event_name(ControlEventType type);

// Rejection vocabulary shared by the control plane and telemetry.
constexpr const char * kErrUnauthorized = "unauthorized";
constexpr const char * kErrForbidden = "forbidden";
constexpr const char * kErrBusy = "busy";
constexpr const char * kErrInvalidState = "invalid_state";
constexpr const char * kErrTimeout = "timeout";
constexpr const char * kErrStale = "stale";
constexpr const char * kErrInvalidMessage = "invalid_message";

// `control` messages the Data node emits without being asked (the acceptance
// criterion ③ path: a deadman release or an E-stop has to reach the browser
// even when the operator is not polling).
constexpr const char * kStateMessageType = "state";

struct ControlEvent
{
  ControlEventType type = ControlEventType::kUnknown;
  std::string request_id;
  SessionId session_id;
  // `auth` only: the session JWT minted by the signalling service.
  std::string session_token;
  // `recover` only: "auto" or "remote".  `estop` only: reason text.
  std::string target;
  // `takeover` only: whether an admin takes authority away from a live lease.
  bool force = false;
};

struct ControlParseResult
{
  bool ok = false;
  ControlEvent event;
  std::string error_code;
  std::string detail;
};

ControlParseResult parse_control_event(const char * data, size_t size);

// Roles are owned by the signalling service; the Data node never invents one.
enum class Role
{
  kViewer,
  kOperator,
  kAdmin,
  kNone,
};

Role role_from_name(const std::string & name);
const char * role_name(Role role);

// Which control requests a role may issue.  A viewer may only read state, an
// operator drives the robot, an admin additionally takes authority away from
// somebody else (force release).
bool role_allows(Role role, ControlEventType type);

struct Reply
{
  std::string type;
  std::string request_id;
  SessionId session_id;
  bool has_accepted = false;
  bool accepted = false;
  std::string reason;
  std::string authority_mode;
  bool has_token = false;
  uint32_t control_token = 0;
  int64_t lease_ms = 0;
  std::string detail;

  std::string to_json() const;
};

Reply make_error_reply(
  const ControlEvent & event, const std::string & code, const std::string & detail = "");

// Latency bookkeeping for acceptance criterion ⑤.  Samples are milliseconds;
// the percentile is computed over the most recent window so a long run does
// not hide a regression behind ancient history.
class LatencyStats
{
public:
  explicit LatencyStats(size_t window = 512);

  void add(double milliseconds);
  // 0.0 when no sample exists yet.
  double percentile(double fraction) const;
  double max() const;
  size_t count() const {return samples_.size();}
  void clear();

private:
  size_t window_;
  std::deque<double> samples_;
};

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
}  // namespace robot_webrtc
