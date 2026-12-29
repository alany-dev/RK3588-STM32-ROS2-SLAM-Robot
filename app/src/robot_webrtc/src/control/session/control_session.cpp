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

#include "robot_webrtc/control/session/control_session.hpp"

#include "robot_webrtc/common/json/json_object.hpp"
#include "robot_webrtc/control/protocol/motion_frame.hpp"
#include "robot_webrtc/common/auth/session_token.hpp"

namespace robot_webrtc::control
{
using common::JsonBuilder;
using common::JsonObject;
using common::JsonValue;
using common::JwtStatus;
using common::SessionClaims;
using common::verify_session_jwt;

namespace
{
const char * reply_type_for(ControlEventType type)
{
  switch (type) {
    case ControlEventType::kTakeover: return "takeover_result";
    case ControlEventType::kRelease: return "release_result";
    case ControlEventType::kRecover: return "recover_result";
    case ControlEventType::kEstop: return "estop_result";
    case ControlEventType::kRearm: return "rearm_result";
    case ControlEventType::kForceRelease: return "force_release_result";
    case ControlEventType::kStatus: return "status_result";
    case ControlEventType::kAuth: return "auth_result";
    case ControlEventType::kNavGoal: return "nav_goal_result";
    case ControlEventType::kNavCancel: return "nav_cancel_result";
    case ControlEventType::kMediaAction: return "media_action_result";
    case ControlEventType::kUnknown: return "error";
  }
  return "error";
}

std::string state_json(
  const ControlArbiter & arbiter, int64_t now_ns, const std::string & type,
  const std::string & request_id, const SessionId & session_id)
{
  const ControlState & state = arbiter.state();
  JsonBuilder builder;
  builder.string("type", type.empty() ? kStateMessageType : type);
  if (!request_id.empty()) {
    builder.string("request_id", request_id);
  }
  builder.string("session_id", session_id);
  builder.string("authority_mode", authority_mode_name(state.mode));
  builder.string("active_controller_id", state.active_controller_id);
  builder.boolean("estop_latched", state.estop.latched);
  builder.boolean("motion_armed", state.motion_armed);
  builder.string("nav_goal_state", state.nav_goal_state);
  builder.integer(
    "lease_remaining_ms",
    static_cast<int64_t>(arbiter.lease_remaining_ms(now_ns)));
  builder.integer("lease_ms", static_cast<int64_t>(arbiter.params().lease_ns / 1'000'000));
  builder.string("last_reject_reason", state.last_reject_reason);
  builder.string("last_transition_reason", state.last_transition_reason);
  return builder.str();
}

// Builds the paired `nav_goal_result`/`nav_cancel_result`.  Both carry the same
// navigation fields whether they accept or refuse, so a browser can render the
// current Nav2 state from the reply instead of waiting for the next telemetry
// tick.
Reply nav_reply(
  const std::string & type, const std::string & request_id,
  const SessionId & session_id, const NavGoalOutcome & outcome)
{
  Reply reply;
  reply.type = type;
  reply.request_id = request_id;
  reply.session_id = session_id;
  reply.has_accepted = true;
  reply.accepted = outcome.accepted;
  reply.reason = outcome.reason;
  reply.detail = outcome.detail;
  reply.nav_fields = true;
  reply.nav_state = outcome.nav_state;
  reply.active_goal_id = outcome.active_goal_id;
  reply.waypoint_count = outcome.waypoint_count;
  return reply;
}
}  // namespace

ControlSessionManager::ControlSessionManager(
  ControlArbiter & arbiter, ControllerSessionConfig config, WallClockFn wall_clock_ns)
: arbiter_(arbiter),
  config_(std::move(config)),
  wall_clock_ns_(std::move(wall_clock_ns))
{
}

void ControlSessionManager::register_session(const SessionId & session_id, SendFn send)
{
  Session session;
  session.id = session_id;
  session.send = std::move(send);
  sessions_[session_id] = std::move(session);
}

void ControlSessionManager::unregister_session(const SessionId & session_id)
{
  sessions_.erase(session_id);
  if (pending_.connection_id == session_id) {
    pending_ = PendingTakeover{};
  }
  for (auto entry = pending_nav_goals_.begin(); entry != pending_nav_goals_.end(); ) {
    if (entry->second.connection_id == session_id) {
      entry = pending_nav_goals_.erase(entry);
    } else {
      ++entry;
    }
  }
}

ControlSessionManager::Session * ControlSessionManager::find(const SessionId & session_id)
{
  const auto it = sessions_.find(session_id);
  return it == sessions_.end() ? nullptr : &it->second;
}

const ControlSessionManager::Session * ControlSessionManager::find(
  const SessionId & session_id) const
{
  const auto it = sessions_.find(session_id);
  return it == sessions_.end() ? nullptr : &it->second;
}

Role ControlSessionManager::role_of(const SessionId & session_id) const
{
  const Session * session = find(session_id);
  return session == nullptr ? Role::kNone : session->role;
}

std::vector<std::pair<SessionId, Role>> ControlSessionManager::authenticated_sessions() const
{
  std::vector<std::pair<SessionId, Role>> result;
  for (const auto & entry : sessions_) {
    if (entry.second.authenticated) {
      result.emplace_back(entry.first, entry.second.role);
    }
  }
  return result;
}

void ControlSessionManager::reply(const Session & session, const Reply & result)
{
  if (session.send) {
    session.send(session.id, result.to_json());
  }
}

void ControlSessionManager::fail(
  const Session & session, const ControlEvent & event, const std::string & code,
  const std::string & detail)
{
  Reply result = make_error_reply(event, code, detail);
  result.session_id = session.id;
  reply(session, result);
}

void ControlSessionManager::send_state(const Session & session, const std::string & type)
{
  if (!session.send) {
    return;
  }
  const int64_t now_ns = arbiter_last_now_ns_;
  session.send(session.id, state_json(arbiter_, now_ns, type, "", session.id));
}

void ControlSessionManager::broadcast(const std::string & json)
{
  for (auto & entry : sessions_) {
    if (entry.second.authenticated && entry.second.send) {
      entry.second.send(entry.first, json);
    }
  }
}

void ControlSessionManager::handle_control_message(
  const SessionId & connection_id, const std::string & payload)
{
  Session * session = find(connection_id);
  if (session == nullptr) {
    return;
  }
  const ControlParseResult parsed = parse_control_event(payload.data(), payload.size());
  if (!parsed.ok) {
    ControlEvent error_event;
    // Best effort: surface the request_id so the browser can fail the caller.
    JsonObject object;
    std::string error;
    if (object.parse(payload.data(), payload.size(), error)) {
      JsonValue value;
      if (object.get("request_id", value) && value.is_string()) {
        error_event.request_id = value.text;
      }
      // A malformed navigation request is still paired: the browser waits on
      // `nav_goal_result`/`nav_cancel_result` by request_id, not on `error`.
      if (object.get("type", value) && value.is_string()) {
        if (value.text == "nav_goal_request") {
          error_event.type = ControlEventType::kNavGoal;
        } else if (value.text == "nav_cancel_request") {
          error_event.type = ControlEventType::kNavCancel;
        } else if (value.text == "media_action_request") {
          error_event.type = ControlEventType::kMediaAction;
        }
      }
    }
    error_event.session_id = connection_id;
    fail(*session, error_event, parsed.error_code, parsed.detail);
    return;
  }
  const ControlEvent & event = parsed.event;
  const int64_t now_ns = wall_clock_ns_ ? wall_clock_ns_() : 0;

  if (event.type == ControlEventType::kAuth) {
    handle_auth(*session, event);
    return;
  }
  if (!session->authenticated) {
    fail(*session, event, kErrUnauthorized, "auth required");
    return;
  }
  if (!event.session_id.empty() && event.session_id != connection_id) {
    fail(*session, event, kErrUnauthorized, "session_id mismatch");
    return;
  }
  if (!role_allows(session->role, event.type)) {
    fail(*session, event, kErrForbidden, std::string("role ") + role_name(session->role));
    return;
  }

  switch (event.type) {
    case ControlEventType::kTakeover: handle_takeover(*session, event, now_ns); break;
    case ControlEventType::kRelease: handle_release(*session, event, now_ns); break;
    case ControlEventType::kRecover: handle_recover(*session, event, now_ns); break;
    case ControlEventType::kEstop: handle_estop(*session, event, now_ns); break;
    case ControlEventType::kRearm: handle_rearm(*session, event, now_ns); break;
    case ControlEventType::kForceRelease: handle_force_release(*session, event, now_ns); break;
    case ControlEventType::kStatus: handle_status(*session, event, now_ns); break;
    case ControlEventType::kNavGoal: handle_nav_goal(*session, event, now_ns); break;
    case ControlEventType::kNavCancel: handle_nav_cancel(*session, event, now_ns); break;
    case ControlEventType::kMediaAction: handle_media_action(*session, event); break;
    case ControlEventType::kAuth:
    case ControlEventType::kUnknown:
      fail(*session, event, kErrInvalidMessage);
      break;
  }
}

void ControlSessionManager::handle_auth(const Session & session, const ControlEvent & event)
{
  Session * mutable_session = find(session.id);
  if (mutable_session == nullptr) {
    return;
  }
  const std::string & secret = config_.jwt_secret;
  if (secret.empty()) {
    if (!config_.allow_unverified_sessions) {
      fail(*mutable_session, event, kErrUnauthorized, "jwt_secret not configured");
      return;
    }
    // Dev fallback: signalling already proved this browser is paired with the
    // robot, but the role is NOT trusted beyond the connection's own lifecycle:
    // peers get the minimum role that can still stop the robot.
    mutable_session->authenticated = true;
    mutable_session->unverified = true;
    mutable_session->role = Role::kOperator;
    // The connection id IS the signalling session id for this endpoint, so the
    // arity of the check below is unchanged; the token minted later is bound to
    // it exactly like the verified path.
    mutable_session->controller_id = session.id;
    mutable_session->expires_at_unix = 0;
    Reply result;
    result.type = reply_type_for(event.type);
    result.request_id = event.request_id;
    result.session_id = session.id;
    result.has_accepted = true;
    result.accepted = true;
    result.authority_mode = authority_mode_name(arbiter_.state().mode);
    result.detail = "unverified_session";
    reply(*mutable_session, result);
    send_state(*mutable_session, "state");
    return;
  }

  SessionClaims claims;
  const int64_t now_unix = wall_clock_ns_ ? wall_clock_ns_() / 1'000'000'000 : 0;
  const JwtStatus status = verify_session_jwt(event.session_token, secret, now_unix, claims);
  if (status != JwtStatus::kOk) {
    fail(*mutable_session, event, kErrUnauthorized, jwt_status_name(status));
    return;
  }
  if (!config_.robot_id.empty() && claims.robot_id != config_.robot_id) {
    fail(*mutable_session, event, kErrUnauthorized, "robot_id mismatch");
    return;
  }
  const Role role = role_from_name(claims.role);
  if (role == Role::kNone) {
    fail(*mutable_session, event, kErrForbidden, "unknown role");
    return;
  }
  if (!event.session_id.empty() && event.session_id != claims.sid) {
    fail(*mutable_session, event, kErrUnauthorized, "session_id mismatch");
    return;
  }
  mutable_session->authenticated = true;
  mutable_session->unverified = false;
  mutable_session->role = role;
  // The controller identity is the *signalling* session id, so a role change or
  // a kick on the signalling service invalidates the token this session uses.
  mutable_session->controller_id = claims.sid;
  mutable_session->expires_at_unix = claims.expires_at_unix;
  Reply result;
  result.type = reply_type_for(event.type);
  result.request_id = event.request_id;
  result.session_id = session.id;
  result.has_accepted = true;
  result.accepted = true;
  result.authority_mode = authority_mode_name(arbiter_.state().mode);
  reply(*mutable_session, result);
  send_state(*mutable_session, "state");
}

bool ControlSessionManager::session_owns_authority(const Session & session) const
{
  const ControlState & state = arbiter_.state();
  return !session.controller_id.empty() && state.active_controller_id == session.controller_id;
}

void ControlSessionManager::handle_takeover(
  const Session & session, const ControlEvent & event, int64_t now_ns)
{
  if (pending_.deadline_ns != 0 && now_ns <= pending_.deadline_ns) {
    fail(session, event, kErrBusy, "takeover in progress");
    return;
  }
  const bool force = event.force && session.role == Role::kAdmin;
  std::string reason;
  if (!arbiter_.begin_takeover(session.controller_id, force, now_ns, reason)) {
    fail(session, event, reason);
    return;
  }
  pending_.connection_id = session.id;
  pending_.request_id = event.request_id;
  pending_.controller_id = session.controller_id;
  pending_.deadline_ns = now_ns + config_.takeover_grace_ns;
  // Start the Nav2 cancellation before the first pump: the gate only opens on
  // an answer, and a robot with no Nav2 answers immediately.
  request_nav_cancel(now_ns);
  // The result is deferred until Nav2 confirms the cancel and the robot has
  // settled; `pump_takeover` matches it back by request_id.
  pump_takeover(now_ns);
}

void ControlSessionManager::request_nav_cancel(int64_t now_ns)
{
  if (config_.start_nav_cancel) {
    config_.start_nav_cancel(now_ns);
    return;
  }
  // No Nav2 in this deployment: nothing to cancel, so the gate is already
  // satisfied and only the standstill check remains.
  arbiter_.nav_cancel_progress(NavCancelResult::kConfirmed);
}

void ControlSessionManager::pump_takeover(int64_t now_ns)
{
  if (pending_.deadline_ns == 0) {
    return;
  }
  Session * session = find(pending_.connection_id);
  if (session == nullptr) {
    pending_ = PendingTakeover{};
    return;
  }
  std::string reason;
  const ControlState & state = arbiter_.state();
  if (state.mode == AuthorityMode::kRemote && session_owns_authority(*session)) {
    const std::string controller_id = pending_.controller_id;
    const std::string request_id = pending_.request_id;
    pending_ = PendingTakeover{};
    Reply result;
    result.type = "takeover_result";
    result.request_id = request_id;
    result.session_id = session->id;
    result.has_accepted = true;
    result.accepted = true;
    result.authority_mode = authority_mode_name(state.mode);
    // The token was issued when the takeover began; handing it out only now
    // means the browser could not have driven the robot during the wait.
    result.has_token = true;
    result.control_token = arbiter_.state().control_token;
    result.lease_ms = arbiter_.params().lease_ns / 1'000'000;
    (void)controller_id;
    reply(*session, result);
    send_state(*session, "state");
    return;
  }
  if (state.mode != AuthorityMode::kWaitingForNav2Cancel) {
    // The arbiter bailed out (E-stop, cancel timeout, Nav2 unavailable...).
    const std::string request_id = pending_.request_id;
    const std::string reason_code = state.mode == AuthorityMode::kSafeStop ?
      (state.last_transition_reason.find("timeout") != std::string::npos ? kErrTimeout :
      kErrInvalidState) : kErrInvalidState;
    pending_ = PendingTakeover{};
    ControlEvent event;
    event.type = ControlEventType::kTakeover;
    event.request_id = request_id;
    event.session_id = session->id;
    fail(*session, event, reason_code, state.last_transition_reason);
    return;
  }
  if (arbiter_.complete_takeover(now_ns, reason)) {
    pump_takeover(now_ns);
  }
}

void ControlSessionManager::handle_release(
  const Session & session, const ControlEvent & event, int64_t now_ns)
{
  if (!session_owns_authority(session)) {
    fail(session, event, kErrUnauthorized, "not the active controller");
    return;
  }
  std::string reason;
  Reply result;
  result.type = reply_type_for(event.type);
  result.request_id = event.request_id;
  result.session_id = session.id;
  result.has_accepted = true;
  if (!arbiter_.release_to_auto(now_ns, reason)) {
    result.accepted = false;
    result.reason = reason;
  } else {
    result.accepted = true;
    result.authority_mode = authority_mode_name(arbiter_.state().mode);
    pending_ = PendingTakeover{};
  }
  reply(session, result);
  send_state(session, "state");
}

void ControlSessionManager::handle_recover(
  const Session & session, const ControlEvent & event, int64_t now_ns)
{
  std::string reason;
  if (!arbiter_.recover(
      event.target == "auto" ? AuthorityMode::kAuto : AuthorityMode::kRemote,
      session.controller_id, now_ns, reason))
  {
    fail(session, event, reason);
    return;
  }
  Reply result;
  result.type = reply_type_for(event.type);
  result.request_id = event.request_id;
  result.session_id = session.id;
  result.has_accepted = true;
  result.accepted = true;
  result.authority_mode = authority_mode_name(arbiter_.state().mode);
  if (event.target == "remote") {
    // RECOVER_TO_REMOTE re-runs the takeover gate; the token follows once the
    // robot has stopped and Nav2 is cancelled, exactly like a fresh takeover.
    pending_.connection_id = session.id;
    pending_.request_id = event.request_id;
    pending_.controller_id = session.controller_id;
    pending_.deadline_ns = now_ns + config_.takeover_grace_ns;
    request_nav_cancel(now_ns);
    pump_takeover(now_ns);
    send_state(session, "state");
    return;
  }
  reply(session, result);
  send_state(session, "state");
}

void ControlSessionManager::handle_estop(
  const Session & session, const ControlEvent & event, int64_t now_ns)
{
  const std::string reason = event.target.empty() ? "remote_estop" : event.target;
  arbiter_.request_estop(now_ns, reason);
  pending_ = PendingTakeover{};
  Reply result;
  result.type = reply_type_for(event.type);
  result.request_id = event.request_id;
  result.session_id = session.id;
  result.has_accepted = true;
  result.accepted = true;
  result.authority_mode = authority_mode_name(arbiter_.state().mode);
  reply(session, result);
  send_state(session, "state");
}

void ControlSessionManager::handle_rearm(
  const Session & session, const ControlEvent & event, int64_t now_ns)
{
  if (arbiter_.state().estop.latched) {
    fail(session, event, kErrInvalidState, "release estop before rearm");
    return;
  }
  Reply result;
  result.type = reply_type_for(event.type);
  result.request_id = event.request_id;
  result.session_id = session.id;
  result.has_accepted = true;
  if (!arbiter_.state().estop.rearm_required) {
    // Already armed: idempotent success keeps the Web UI simple.
    result.accepted = true;
  } else {
    arbiter_.set_motion_armed(true, now_ns);
    result.accepted = arbiter_.state().motion_armed;
    if (!result.accepted) {
      result.reason = arbiter_.state().last_reject_reason;
    }
  }
  result.authority_mode = authority_mode_name(arbiter_.state().mode);
  reply(session, result);
  send_state(session, "state");
}

void ControlSessionManager::handle_force_release(
  const Session & session, const ControlEvent & event, int64_t now_ns)
{
  std::string reason;
  if (!arbiter_.force_release(now_ns, reason)) {
    fail(session, event, reason);
    return;
  }
  pending_ = PendingTakeover{};
  Reply result;
  result.type = reply_type_for(event.type);
  result.request_id = event.request_id;
  result.session_id = session.id;
  result.has_accepted = true;
  result.accepted = true;
  result.authority_mode = authority_mode_name(arbiter_.state().mode);
  reply(session, result);
  broadcast(state_json(arbiter_, now_ns, "state", "", ""));
}

void ControlSessionManager::handle_status(
  const Session & session, const ControlEvent & event, int64_t now_ns)
{
  if (session.send) {
    session.send(
      session.id,
      state_json(arbiter_, now_ns, "status_result", event.request_id, session.id));
  }
}

// Web target/cruise dispatch (ticket 15).  The wire contract from
// `.scratch/robot-webrtc/issues/13-control-protocol.md` §需求变更: operator or
// admin, arbiter in AUTO, E-stop cleared and re-armed, and no goal already
// active.  A refusal is final and answered in place; an accepted request is
// paired later by the node once Nav2 has answered the action goal, so the
// browser never infers acceptance from a telemetry tick.
void ControlSessionManager::handle_nav_goal(
  const Session & session, const ControlEvent & event, int64_t now_ns)
{
  (void)now_ns;
  const ControlState & state = arbiter_.state();
  NavGoalOutcome outcome;
  outcome.waypoint_count = static_cast<int>(event.poses.size());
  outcome.nav_state = state.nav_goal_state;
  if (state.estop.latched) {
    outcome.reason = "estop_latched";
    outcome.detail = "release the E-stop and re-arm before navigating";
    send_nav_goal_result(session, event.request_id, outcome);
    return;
  }
  if (!state.motion_armed) {
    outcome.reason = "motion_disarmed";
    outcome.detail = "re-arm motion before navigating";
    send_nav_goal_result(session, event.request_id, outcome);
    return;
  }
  if (state.mode != AuthorityMode::kAuto) {
    outcome.reason = "invalid_state";
    outcome.detail = std::string("authority is ") + authority_mode_name(state.mode);
    send_nav_goal_result(session, event.request_id, outcome);
    return;
  }
  if (config_.nav_goal_busy && config_.nav_goal_busy()) {
    outcome.reason = "busy";
    outcome.detail = "a Nav2 goal is already active";
    send_nav_goal_result(session, event.request_id, outcome);
    return;
  }
  if (!config_.start_nav_goal) {
    outcome.reason = "invalid_state";
    outcome.detail = "Nav2 goal dispatch is not configured";
    send_nav_goal_result(session, event.request_id, outcome);
    return;
  }
  NavGoalRequestInfo request;
  request.connection_id = session.id;
  request.request_id = event.request_id;
  request.controller_id = session.controller_id;
  request.poses = event.poses;
  const uint64_t token = next_nav_goal_token_++;
  outcome = config_.start_nav_goal(request, token);
  if (!outcome.accepted) {
    send_nav_goal_result(session, event.request_id, outcome);
    return;
  }
  PendingNavGoal pending;
  pending.connection_id = session.id;
  pending.request_id = event.request_id;
  pending.waypoint_count = outcome.waypoint_count;
  pending_nav_goals_[token] = pending;
  // The browser's first answer is the deferred one from `complete_nav_goal`
  // (Nav2 accepted or refused the action goal).  Nothing is sent here yet so a
  // slow server cannot be mistaken for a rejection.
}

void ControlSessionManager::handle_nav_cancel(
  const Session & session, const ControlEvent & event, int64_t now_ns)
{
  (void)now_ns;
  NavGoalOutcome outcome;
  outcome.nav_state = arbiter_.state().nav_goal_state;
  if (!config_.cancel_nav_goal) {
    outcome.reason = "invalid_state";
    outcome.detail = "Nav2 goal cancellation is not configured";
    send_nav_goal_result(session, event.request_id, outcome);
    return;
  }
  const NavCancelOutcome cancel = config_.cancel_nav_goal();
  outcome.accepted = cancel.accepted;
  outcome.reason = cancel.reason;
  outcome.detail = cancel.detail;
  outcome.nav_state = cancel.nav_state;
  outcome.active_goal_id = cancel.active_goal_id;
  reply(session, nav_reply("nav_cancel_result", event.request_id, session.id, outcome));
  send_state(session, "state");
}

void ControlSessionManager::handle_media_action(
  const Session & session, const ControlEvent & event)
{
  Reply result;
  result.type = "media_action_result";
  result.request_id = event.request_id;
  result.session_id = session.id;
  result.has_accepted = true;
  if (!config_.media_action_handler) {
    result.accepted = false;
    result.reason = kErrInvalidState;
    result.detail = "media action bridge is not configured";
  } else {
    std::string error;
    result.accepted = config_.media_action_handler(
      event.media_action, event.media_target, error);
    if (!result.accepted) {
      result.reason = kErrInvalidState;
      result.detail = error;
    }
  }
  reply(session, result);
}

void ControlSessionManager::send_nav_goal_result(
  const Session & session, const std::string & request_id, const NavGoalOutcome & outcome)
{
  reply(session, nav_reply("nav_goal_result", request_id, session.id, outcome));
  send_state(session, "state");
}

bool ControlSessionManager::complete_nav_goal(uint64_t token, const NavGoalOutcome & outcome)
{
  const auto entry = pending_nav_goals_.find(token);
  if (entry == pending_nav_goals_.end()) {
    return false;
  }
  const PendingNavGoal pending = entry->second;
  pending_nav_goals_.erase(entry);
  Session * session = find(pending.connection_id);
  if (session == nullptr) {
    return false;
  }
  NavGoalOutcome filled = outcome;
  if (filled.waypoint_count == 0) {
    filled.waypoint_count = pending.waypoint_count;
  }
  if (filled.nav_state.empty()) {
    filled.nav_state = arbiter_.state().nav_goal_state;
  }
  reply(*session, nav_reply("nav_goal_result", pending.request_id, session->id, filled));
  send_state(*session, "state");
  return true;
}

bool ControlSessionManager::handle_motion_frame(
  const SessionId & connection_id, const uint8_t * data, size_t size, int64_t now_ns)
{
  const Session * session = find(connection_id);
  if (session == nullptr || !session->authenticated) {
    return false;
  }
  if (!role_allows(session->role, ControlEventType::kTakeover)) {
    // A viewer's motion frames are dropped before they can touch the arbiter.
    return false;
  }
  RawMotionFrame frame;
  if (!parse_motion_frame(data, size, frame)) {
    return false;
  }
  if (frame.estop_request()) {
    arbiter_.request_estop(now_ns, "remote_estop_frame");
    pending_ = PendingTakeover{};
    return true;
  }
  RemoteIntent intent;
  intent.linear = frame.linear;
  intent.steering = frame.steering;
  intent.angular = frame.angular;
  intent.gimbal_pan = frame.gimbal_pan;
  intent.gimbal_tilt = frame.gimbal_tilt;
  intent.deadman = frame.deadman();
  intent.enabled = frame.enabled();
  return arbiter_.remote_motion(
    session->controller_id, frame.control_token, frame.seq, intent, now_ns);
}

void ControlSessionManager::tick(int64_t now_ns)
{
  arbiter_last_now_ns_ = now_ns;
  const std::string mode_before = authority_mode_name(arbiter_.state().mode);
  const std::string reason_before = arbiter_.state().last_transition_reason;
  arbiter_.tick(now_ns);
  pump_takeover(now_ns);
  const std::string mode_after = authority_mode_name(arbiter_.state().mode);
  const std::string reason_after = arbiter_.state().last_transition_reason;
  if (mode_after != last_broadcast_mode_ || reason_after != last_broadcast_reason_ ||
    mode_after != mode_before || reason_after != reason_before)
  {
    last_broadcast_mode_ = mode_after;
    last_broadcast_reason_ = reason_after;
    broadcast(state_json(arbiter_, now_ns, "state", "", ""));
  }
}

void ControlSessionManager::on_connection_closed(const SessionId & session_id, int64_t now_ns)
{
  const Session * session = find(session_id);
  const bool active_mode =
    arbiter_.state().mode == AuthorityMode::kRemote ||
    arbiter_.state().mode == AuthorityMode::kWaitingForNav2Cancel;
  if (session != nullptr && active_mode && session_owns_authority(*session)) {
    // Losing the WebRTC connection is a deadman release, not an ambiguous
    // timeout: stop immediately and require an explicit recovery.
    arbiter_.enter_safe_stop("connection_closed");
    pending_ = PendingTakeover{};
    broadcast(state_json(arbiter_, now_ns, "state", "", ""));
  } else if (pending_.connection_id == session_id) {
    // The waiting takeover's requester is gone; the arbiter must not keep a
    // forward-facing transition alive with nobody able to complete it.
    pending_ = PendingTakeover{};
    if (arbiter_.state().mode == AuthorityMode::kWaitingForNav2Cancel) {
      arbiter_.enter_safe_stop("requestor_disconnected");
      broadcast(state_json(arbiter_, now_ns, "state", "", ""));
    }
  }
  unregister_session(session_id);
}
}  // namespace robot_webrtc::control
