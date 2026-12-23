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

#include <cstdint>
#include <string>
#include <vector>

// Pure decision logic for the motion-authority arbiter defined by
// \`.scratch/robot-webrtc/issues/12-control-arbitration.md\`.  The ROS node in
// command_arbiter_node.cpp owns topics, actions and timers; everything that can
// be decided from state alone lives here so the safety rules are unit tested
// without a simulator.
namespace robot_webrtc::control
{
enum class AuthorityMode
{
  kAuto,
  kWaitingForNav2Cancel,
  kRemote,
  kSafeStop,
};

const char * authority_mode_name(AuthorityMode mode);

// Orthogonal latch: an E-stop does not change AuthorityMode, it removes motion
// authority and cancellation targets until the operator re-arms.
struct EstopState
{
  bool latched = false;
  bool rearm_required = false;
};

struct OdomState
{
  double linear = 0.0;
  double angular = 0.0;
  int64_t stamp_ns = 0;
  bool valid = false;
};

struct Twist2d
{
  double linear = 0.0;
  double angular = 0.0;
};

struct ControlLimits
{
  double max_linear_mps = 0.20;
  double max_angular_rps = 0.45;
  double max_steer_rad = 0.436;
  double wheelbase_m = 0.218;
  double gimbal_pan_limit_deg = 90.0;
  double gimbal_tilt_limit_deg = 45.0;
};

struct ArbiterParams
{
  int64_t lease_ns = 250'000'000;
  int64_t nav_command_timeout_ns = 250'000'000;
  int64_t nav_cancel_timeout_ns = 3'000'000'000;
  int64_t odom_timeout_ns = 500'000'000;
  double stop_linear_mps = 0.03;
  double stop_angular_rps = 0.03;
  ControlLimits limits;
};

// Normalized operator intent as decoded from a \`motion\` DataChannel frame.
struct RemoteIntent
{
  double linear = 0.0;
  double steering = 0.0;
  double angular = 0.0;
  double gimbal_pan = 0.0;
  double gimbal_tilt = 0.0;
  bool deadman = false;
  bool enabled = false;
};

enum class NavCancelResult
{
  kPending,
  kConfirmed,
  kFailed,
};

struct ControlState
{
  AuthorityMode mode = AuthorityMode::kAuto;
  std::string active_controller_id;
  EstopState estop;
  bool motion_armed = false;
  uint32_t control_token = 0;
  uint32_t next_control_token = 1;
  int64_t remote_last_frame_ns = 0;
  bool remote_frame_seen = false;
  int64_t nav_cancel_deadline_ns = 0;
  int64_t nav_last_command_ns = 0;
  bool nav_command_seen = false;
  uint32_t remote_last_seq = 0;
  std::string last_transition_reason = "startup";
  std::string last_reject_reason;
  RemoteIntent intent;
  std::string nav_goal_state = "idle";
};

class ControlArbiter
{
public:
  explicit ControlArbiter(const ArbiterParams & params);

  // --- input ------------------------------------------------------------
  // Returns true when the command was accepted, false when it was dropped
  // because Nav2 has no authority right now.
  bool nav_command(const Twist2d & twist, int64_t now_ns);
  void odom(const OdomState & odom, int64_t now_ns);
  // Returns false when the mode/token/lease/deadman/order checks fail; the
  // event is recorded in last_reject_reason either way.
  // Expired, out-of-order and replayed frames are dropped (contract §2): the
  // lease is measured on the local arrival clock, so a frame that arrives late
  // must not refresh it either.
  bool remote_motion(
    const std::string & controller_id, uint32_t token, uint32_t seq, const RemoteIntent & intent,
    int64_t arrival_ns);
  void nav_goals(std::vector<std::string> goal_ids);
  // The cancel gate: `kConfirmed` means both Nav2 action servers answered and
  // every goal they listed is terminal; `kFailed` means a server refused.
  // `complete_takeover` refuses to hand over until the gate reports success, so
  // a robot that happened to be standing still cannot skip the cancellation and
  // resume the old goal after a release.  A robot without Nav2 reports success
  // from the node, which is why the arbiter itself has no default here.
  void nav_cancel_progress(NavCancelResult result);

  // --- E-stop -----------------------------------------------------------
  void request_estop(int64_t now_ns, const std::string & reason);
  // Clears the latch but keeps motion disarmed: the operator must re-arm.
  void release_estop(int64_t now_ns);
  void set_motion_armed(bool armed, int64_t now_ns);

  // --- authority transitions -------------------------------------------
  // Returns false (with a reason) when the takeover cannot start.
  bool begin_takeover(
    const std::string & controller_id, bool force, int64_t now_ns, std::string & reason);
  // Pumps WAITING_FOR_NAV2_CANCEL; returns true once the controller is active.
  bool complete_takeover(int64_t now_ns, std::string & reason);
  uint32_t issue_token(std::string & controller_id);
  bool release_to_auto(int64_t now_ns, std::string & reason);
  bool recover(
    AuthorityMode target, const std::string & controller_id, int64_t now_ns,
    std::string & reason);
  bool force_release(int64_t now_ns, std::string & reason);
  void enter_safe_stop(const std::string & reason);
  void enter_auto(const std::string & reason);
  void enter_remote(const std::string & controller_id, int64_t now_ns, const std::string & reason);
  void enter_waiting(int64_t now_ns, const std::string & reason);

  // --- periodic checks --------------------------------------------------
  // Lease expiry, deadman loss and E-stop during takeover; returns true when
  // the mode changed.
  bool tick(int64_t now_ns);
  bool remote_lease_valid(int64_t now_ns) const;
  // REMOTE with a live lease: the robot is still expected to move.
  bool remote_active(int64_t now_ns) const;
  bool nav_command_fresh(int64_t now_ns) const;

  // --- outputs ----------------------------------------------------------
  // The Twist that must be published to /cmd_vel_selected right now.
  Twist2d selected_twist(int64_t now_ns) const;
  // Gimbal is an auxiliary channel: allowed under E-stop, blocked only while
  // the authority transition runs.
  bool gimbal_enabled() const;
  bool steer_cmd_active() const;
  int64_t lease_remaining_ms(int64_t now_ns) const;

  const ControlState & state() const {return state_;}
  const ArbiterParams & params() const {return params_;}

  // Derives the Ackermann-feasible angular rate from the normalized steering
  // intent (no twist mux: this is the single place intent becomes Twist).
  Twist2d intent_to_twist(const RemoteIntent & intent) const;

private:
  void revoke_token();
  void record_reject(const std::string & reason);

  ArbiterParams params_;
  ControlState state_;
  OdomState odom_;
  Twist2d nav_twist_;
  std::vector<std::string> pending_nav_goals_;
  bool nav_cancel_confirmed_ = false;
};
}  // namespace robot_webrtc::control
