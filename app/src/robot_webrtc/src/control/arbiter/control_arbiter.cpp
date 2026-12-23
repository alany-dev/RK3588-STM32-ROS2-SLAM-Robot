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
#include "robot_webrtc/control/arbiter/control_arbiter.hpp"

#include <algorithm>
#include <cmath>

namespace robot_webrtc::control
{
const char * authority_mode_name(AuthorityMode mode)
{
  switch (mode) {
    case AuthorityMode::kAuto: return "AUTO";
    case AuthorityMode::kWaitingForNav2Cancel: return "WAITING_FOR_NAV2_CANCEL";
    case AuthorityMode::kRemote: return "REMOTE";
    case AuthorityMode::kSafeStop: return "SAFE_STOP";
  }
  return "SAFE_STOP";
}

ControlArbiter::ControlArbiter(const ArbiterParams & params)
: params_(params)
{
}

void ControlArbiter::record_reject(const std::string & reason)
{
  state_.last_reject_reason = reason;
}

void ControlArbiter::revoke_token()
{
  // Revoking means the old controller can no longer prove ownership: token 0
  // is never issued, so every frame carrying the old value is stale.
  state_.control_token = 0;
  state_.remote_frame_seen = false;
  state_.remote_last_frame_ns = 0;
  state_.remote_last_seq = 0;
  state_.intent = RemoteIntent{};
}

bool ControlArbiter::nav_command(const Twist2d & twist, int64_t now_ns)
{
  if (state_.mode != AuthorityMode::kAuto || state_.estop.latched || !state_.motion_armed) {
    return false;
  }
  state_.nav_last_command_ns = now_ns;
  state_.nav_command_seen = true;
  nav_twist_ = twist;
  return true;
}

void ControlArbiter::odom(const OdomState & odom, int64_t now_ns)
{
  odom_ = odom;
  odom_.stamp_ns = now_ns;
  odom_.valid = true;
}

void ControlArbiter::nav_goals(std::vector<std::string> goal_ids)
{
  pending_nav_goals_ = std::move(goal_ids);
  // During the cancel gate the state is the gate's, not the goal list's: a
  // goal that Nav2 has not retired yet is exactly what we are waiting for.
  if (state_.mode != AuthorityMode::kWaitingForNav2Cancel) {
    state_.nav_goal_state = pending_nav_goals_.empty() ? "idle" : "active";
  }
}

void ControlArbiter::nav_cancel_progress(NavCancelResult result)
{
  if (result == NavCancelResult::kFailed) {
    enter_safe_stop("nav2_cancel_failed");
    return;
  }
  if (result == NavCancelResult::kConfirmed &&
    state_.mode == AuthorityMode::kWaitingForNav2Cancel)
  {
    nav_cancel_confirmed_ = true;
  }
}

bool ControlArbiter::remote_lease_valid(int64_t now_ns) const
{
  if (state_.mode != AuthorityMode::kRemote || state_.control_token == 0 ||
    !state_.remote_frame_seen)
  {
    return false;
  }
  return now_ns - state_.remote_last_frame_ns <= params_.lease_ns;
}

bool ControlArbiter::remote_active(int64_t now_ns) const
{
  return state_.mode == AuthorityMode::kRemote && remote_lease_valid(now_ns) &&
         state_.intent.deadman && state_.intent.enabled;
}

bool ControlArbiter::nav_command_fresh(int64_t now_ns) const
{
  return state_.nav_command_seen &&
         now_ns - state_.nav_last_command_ns <= params_.nav_command_timeout_ns;
}

bool ControlArbiter::remote_motion(
  const std::string & controller_id, uint32_t token, uint32_t seq, const RemoteIntent & intent,
  int64_t arrival_ns)
{
  if (state_.mode != AuthorityMode::kRemote) {
    record_reject("invalid_state");
    return false;
  }
  if (state_.estop.latched) {
    record_reject("estop_latched");
    return false;
  }
  if (token == 0 || token != state_.control_token || controller_id != state_.active_controller_id) {
    record_reject("unauthorized");
    return false;
  }
  // A frame older than the lease is late, not current: accepting it would let a
  // queued burst hold authority after the operator let go.
  if (state_.remote_frame_seen && arrival_ns - state_.remote_last_frame_ns > params_.lease_ns) {
    record_reject("stale");
    return false;
  }
  if (state_.remote_frame_seen && seq <= state_.remote_last_seq) {
    record_reject("stale_sequence");
    return false;
  }
  // A frame that drops the deadman is accepted: it carries the operator's
  // zero intent (and the arrival time the latency budget needs), and tick()
  // turns it into SAFE_STOP. Rejecting it here would leave REMOTE holding the
  // previous speed for a whole tick period after a blur or a hidden tab.
  state_.remote_frame_seen = true;
  state_.remote_last_seq = seq;
  state_.remote_last_frame_ns = arrival_ns;
  state_.intent = intent;
  return true;
}

Twist2d ControlArbiter::intent_to_twist(const RemoteIntent & intent) const
{
  const ControlLimits & limits = params_.limits;
  Twist2d twist;
  const double forward = std::clamp(intent.linear, -1.0, 1.0) * limits.max_linear_mps;
  const double steering = std::clamp(intent.steering, -1.0, 1.0) * limits.max_steer_rad;
  const double wheel_omega = forward * std::tan(steering) / limits.wheelbase_m;
  const double capped_omega = std::clamp(
    wheel_omega, -limits.max_angular_rps,
    limits.max_angular_rps);
  if (std::fabs(capped_omega - wheel_omega) > 1e-9) {
    // Ackermann feasibility failed: turn first by trading forward speed down
    // until the curvature limit is satisfied instead of spinning in place.
    const double curvature = std::fabs(std::tan(steering)) / limits.wheelbase_m;
    const double feasible_forward = curvature > 1e-9 ? limits.max_angular_rps / curvature : forward;
    twist.linear = std::copysign(std::min(std::fabs(forward), feasible_forward), forward);
    twist.angular = std::copysign(limits.max_angular_rps, wheel_omega);
  } else {
    twist.linear = forward;
    twist.angular = capped_omega;
  }
  // The angular intent axis is unused: a single-steer chassis derives heading
  // change from steering curvature, never from an in-place rotation.
  return twist;
}

Twist2d ControlArbiter::selected_twist(int64_t now_ns) const
{
  Twist2d zero;
  if (state_.estop.latched || !state_.motion_armed) {
    return zero;
  }
  switch (state_.mode) {
    case AuthorityMode::kAuto:
      return nav_command_fresh(now_ns) ? nav_twist_ : zero;
    case AuthorityMode::kRemote:
      if (!remote_lease_valid(now_ns) || !state_.intent.deadman || !state_.intent.enabled) {
        return zero;
      }
      return intent_to_twist(state_.intent);
    case AuthorityMode::kWaitingForNav2Cancel:
    case AuthorityMode::kSafeStop:
      return zero;
  }
  return zero;
}

bool ControlArbiter::gimbal_enabled() const
{
  return state_.mode != AuthorityMode::kWaitingForNav2Cancel;
}

bool ControlArbiter::steer_cmd_active() const
{
  return state_.estop.latched && state_.mode != AuthorityMode::kWaitingForNav2Cancel;
}

int64_t ControlArbiter::lease_remaining_ms(int64_t now_ns) const
{
  if (state_.mode != AuthorityMode::kRemote || !state_.remote_frame_seen) {
    return 0;
  }
  const int64_t remaining = params_.lease_ns - (now_ns - state_.remote_last_frame_ns);
  return remaining > 0 ? remaining / 1'000'000 : 0;
}

void ControlArbiter::enter_safe_stop(const std::string & reason)
{
  revoke_token();
  state_.mode = AuthorityMode::kSafeStop;
  state_.active_controller_id.clear();
  state_.last_transition_reason = reason;
  state_.nav_goal_state = "idle";
}

void ControlArbiter::enter_auto(const std::string & reason)
{
  revoke_token();
  state_.mode = AuthorityMode::kAuto;
  state_.active_controller_id.clear();
  state_.last_transition_reason = reason;
  state_.nav_command_seen = false;
  state_.nav_goal_state = "idle";
}

void ControlArbiter::enter_remote(
  const std::string & controller_id, int64_t now_ns, const std::string & reason)
{
  state_.mode = AuthorityMode::kRemote;
  state_.active_controller_id = controller_id;
  // The token is minted here, at the moment authority is granted, never before:
  // the waiting window runs with token 0 so nothing can move during the gate.
  std::string issued_to;
  issue_token(issued_to);
  state_.remote_frame_seen = false;
  state_.remote_last_frame_ns = now_ns;
  state_.last_transition_reason = reason;
  // The gate stayed shut through the wait, so the old goal list is spent: it is
  // only re-armed by Nav2 publishing a new goal.
  state_.nav_goal_state = "idle";
}

void ControlArbiter::enter_waiting(int64_t now_ns, const std::string & reason)
{
  revoke_token();
  state_.mode = AuthorityMode::kWaitingForNav2Cancel;
  state_.nav_cancel_deadline_ns = now_ns + params_.nav_cancel_timeout_ns;
  state_.last_transition_reason = reason;
  // Every attempt re-arms the gate: a stale confirmation from an earlier
  // takeover must never let a new one through.
  nav_cancel_confirmed_ = false;
  state_.nav_goal_state = pending_nav_goals_.empty() ? "idle" : "canceling";
}

bool ControlArbiter::begin_takeover(
  const std::string & controller_id, bool force, int64_t now_ns, std::string & reason)
{
  if (state_.estop.latched) {
    reason = "estop_latched";
    return false;
  }
  if (!state_.motion_armed) {
    reason = "motion_disarmed";
    return false;
  }
  if (state_.mode == AuthorityMode::kWaitingForNav2Cancel) {
    reason = "busy";
    return false;
  }
  if (state_.mode == AuthorityMode::kRemote && !force && remote_lease_valid(now_ns) &&
    state_.active_controller_id != controller_id)
  {
    reason = "busy";
    return false;
  }
  if (state_.mode == AuthorityMode::kSafeStop) {
    reason = "invalid_state";
    return false;
  }
  if (state_.mode == AuthorityMode::kRemote) {
    // Same controller re-requesting keeps its authority; NAV2 cancel is moot
    // but the stop-and-settle gate still runs so the takeover is uniform.
    revoke_token();
  }
  enter_waiting(now_ns, "takeover_requested");
  state_.active_controller_id = controller_id;
  reason.clear();
  return true;
}

bool ControlArbiter::complete_takeover(int64_t now_ns, std::string & reason)
{
  if (state_.mode != AuthorityMode::kWaitingForNav2Cancel) {
    reason = "invalid_state";
    return false;
  }
  if (state_.estop.latched) {
    enter_safe_stop("estop_during_takeover");
    reason = "estop_latched";
    return false;
  }
  if (now_ns > state_.nav_cancel_deadline_ns) {
    enter_safe_stop("nav2_cancel_timeout");
    reason = "timeout";
    return false;
  }
  // Nav2 has to say the old goal is gone before the browser may drive: a
  // standing robot is not proof that nobody will resume the goal later.
  if (!nav_cancel_confirmed_) {
    reason = "waiting_nav2_cancel";
    return false;
  }
  if (!odom_.valid || now_ns - odom_.stamp_ns > params_.odom_timeout_ns) {
    reason = "waiting_odom";
    return false;
  }
  if (std::fabs(odom_.linear) > params_.stop_linear_mps ||
    std::fabs(odom_.angular) > params_.stop_angular_rps)
  {
    reason = "waiting_still";
    return false;
  }
  enter_remote(state_.active_controller_id, now_ns, "takeover_complete");
  reason.clear();
  return true;
}

uint32_t ControlArbiter::issue_token(std::string & controller_id)
{
  controller_id = state_.active_controller_id;
  state_.control_token = state_.next_control_token++;
  if (state_.next_control_token == 0) {
    state_.next_control_token = 1;
  }
  return state_.control_token;
}

bool ControlArbiter::release_to_auto(int64_t now_ns, std::string & reason)
{
  if (state_.estop.latched) {
    reason = "estop_latched";
    return false;
  }
  if (!state_.motion_armed) {
    reason = "motion_disarmed";
    return false;
  }
  if (state_.mode != AuthorityMode::kRemote) {
    reason = "invalid_state";
    return false;
  }
  // We own the output here, so we stop publishing motion before handing the
  // channel back: no residual velocity survives the release (the smoother and
  // gateway keep their own timeouts as the second line of defence).
  enter_auto("release_requested");
  (void)now_ns;
  reason.clear();
  return true;
}

bool ControlArbiter::recover(
  AuthorityMode target, const std::string & controller_id, int64_t now_ns, std::string & reason)
{
  // RECOVER_TO_AUTO is the only way an operator bounces ordinary modes (AUTO,
  // REMOTE after a release) back to the idle state; RECOVER_TO_REMOTE is the
  // escape hatch out of SAFE_STOP and nothing else, because it re-runs the
  // takeover gate and would otherwise be a second takeover path.
  if (target == AuthorityMode::kRemote) {
    if (state_.mode != AuthorityMode::kSafeStop) {
      reason = "invalid_state";
      return false;
    }
  } else if (state_.mode == AuthorityMode::kWaitingForNav2Cancel) {
    reason = "invalid_state";
    return false;
  }
  if (state_.estop.latched) {
    reason = "estop_latched";
    return false;
  }
  if (!state_.motion_armed) {
    reason = "motion_disarmed";
    return false;
  }
  if (target == AuthorityMode::kAuto) {
    enter_auto("recover_auto");
    reason.clear();
    return true;
  }
  if (controller_id.empty()) {
    reason = "unauthorized";
    return false;
  }
  // SAFE_STOP -> REMOTE never reuses the old authority: it re-runs the full
  // takeover gate (Nav2 cancel + settle) under a fresh token.
  enter_waiting(now_ns, "recover_remote");
  state_.active_controller_id = controller_id;
  reason.clear();
  return true;
}

bool ControlArbiter::force_release(int64_t now_ns, std::string & reason)
{
  if (state_.mode != AuthorityMode::kRemote &&
    state_.mode != AuthorityMode::kWaitingForNav2Cancel)
  {
    reason = "invalid_state";
    return false;
  }
  enter_safe_stop("admin_force_release");
  (void)now_ns;
  reason.clear();
  return true;
}

void ControlArbiter::request_estop(int64_t now_ns, const std::string & reason)
{
  (void)now_ns;
  state_.estop.latched = true;
  state_.estop.rearm_required = true;
  state_.motion_armed = false;
  revoke_token();
  state_.active_controller_id.clear();
  state_.last_transition_reason = reason;
  if (state_.mode == AuthorityMode::kWaitingForNav2Cancel) {
    state_.mode = AuthorityMode::kSafeStop;
    state_.last_transition_reason = reason + "_during_takeover";
  }
}

void ControlArbiter::release_estop(int64_t now_ns)
{
  (void)now_ns;
  state_.estop.latched = false;
  // The latch clears but motion stays disarmed until set_motion_armed(true).
  state_.motion_armed = false;
  state_.last_transition_reason = "estop_released";
}

void ControlArbiter::set_motion_armed(bool armed, int64_t now_ns)
{
  (void)now_ns;
  if (armed && state_.estop.latched) {
    record_reject("estop_latched");
    return;
  }
  state_.motion_armed = armed;
  if (armed) {
    state_.estop.rearm_required = false;
    state_.last_transition_reason = "rearmed";
  }
}

bool ControlArbiter::tick(int64_t now_ns)
{
  if (state_.estop.latched) {
    return false;
  }
  if (state_.mode == AuthorityMode::kWaitingForNav2Cancel) {
    if (now_ns > state_.nav_cancel_deadline_ns) {
      enter_safe_stop("nav2_cancel_timeout");
      return true;
    }
    std::string reason;
    return complete_takeover(now_ns, reason);
  }
  if (state_.mode == AuthorityMode::kRemote) {
    if (!state_.remote_frame_seen) {
      return false;
    }
    if (!remote_lease_valid(now_ns)) {
      enter_safe_stop("lease_expired");
      return true;
    }
    if (!state_.intent.deadman) {
      enter_safe_stop("deadman_released");
      return true;
    }
    if (!state_.intent.enabled) {
      enter_safe_stop("disabled");
      return true;
    }
  }
  return false;
}
}  // namespace robot_webrtc::control
