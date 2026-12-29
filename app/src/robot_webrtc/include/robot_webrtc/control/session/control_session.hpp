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
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "robot_webrtc/control/arbiter/control_arbiter.hpp"
#include "robot_webrtc/control/protocol/control_protocol.hpp"

namespace robot_webrtc::control
{
// Parameters of an accepted Web navigation request handed to the node for an
// asynchronous Nav2 dispatch.
struct NavGoalRequestInfo
{
  SessionId connection_id;
  std::string request_id;
  std::string controller_id;
  std::vector<NavPose> poses;
};

// Outcome of `nav_goal_request`/`nav_cancel_request`, serialized as the paired
// `nav_goal_result`/`nav_cancel_result`.
struct NavGoalOutcome
{
  bool accepted = false;
  std::string reason;
  std::string detail;
  std::string nav_state;
  std::string active_goal_id;
  int waypoint_count = 0;
};

struct NavCancelOutcome
{
  bool accepted = false;
  std::string reason;
  std::string detail;
  std::string nav_state;
  std::string active_goal_id;
};

struct ControllerSessionConfig
{
  std::string jwt_secret;
  std::string robot_id;
  // Dev-only escape hatch: when the signalling secret is not configured the
  // node still has to be testable, and a browser that completed signalling is
  // the only client that can reach the DataChannel.  The node logs a loud
  // warning and telemetry reports it; production deployments set the secret.
  bool allow_unverified_sessions = false;
  int64_t takeover_grace_ns = 3'000'000'000;
  // Cancels the active Nav2 goal.  The manager calls it exactly when it enters
  // the WAITING_FOR_NAV2_CANCEL gate; an empty hook means "there is no Nav2
  // here", and the gate is released immediately so a bench takeover still
  // works.  The node supplies the real one.
  std::function<void(int64_t)> start_nav_cancel;
  // True while a Nav2 goal (including a pending Web dispatch) is active; a
  // new Web target/cruise request is rejected with `busy` before the callback.
  std::function<bool()> nav_goal_busy;
  // Starts an asynchronous Nav2 goal dispatch. Returning accepted=false rejects
  // immediately; accepted=true defers the paired result until the node calls
  // complete_nav_goal(token, ...).
  std::function<NavGoalOutcome(const NavGoalRequestInfo &, uint64_t token)> start_nav_goal;
  // Issues cancel-all for the current Nav2 goal(s) and reports what happened.
  std::function<NavCancelOutcome()> cancel_nav_goal;
  // Manual media degradation controls (ticket 22): action hold|retry|auto and
  // target all|capture|isp|rga|eis|mpp|rknn|audio|webrtc.  Returns false with
  // an error for an unsupported target or unavailable AV bridge.
  std::function<bool(const std::string &, const std::string &, std::string &)> media_action_handler;
};

using WallClockFn = std::function<int64_t()>;

// Owns the identity of each DataChannel session and the arbiter it may talk
// to.  Every incoming `control` message passes through here, so role checks,
// token binding and the request/result handshake all live in one place.
class ControlSessionManager
{
public:
  using SendFn = std::function<void (const SessionId &, const std::string &)>;

  ControlSessionManager(
    ControlArbiter & arbiter, ControllerSessionConfig config, WallClockFn wall_clock_ns);

  void register_session(const SessionId & session_id, SendFn send);
  void unregister_session(const SessionId & session_id);
  // Handles one reliable `control` message; replies go through the sender of
  // the originating session only.
  void handle_control_message(const SessionId & connection_id, const std::string & payload);
  // Handles one unreliable `motion` frame from a connection; returns false
  // when the frame was rejected (the arbiter keeps its own reject reason).
  bool handle_motion_frame(
    const SessionId & connection_id, const uint8_t * data, size_t size, int64_t now_ns);
  // Called by the node on every tick: pumps deferred takeovers and broadcasts
  // accepted state changes to authenticated sessions.
  void tick(int64_t now_ns);
  void broadcast(const std::string & json);
  // Completes a deferred `nav_goal_request` pairing.  Returns false when the
  // token is unknown (the session closed or the request was rejected).
  bool complete_nav_goal(uint64_t token, const NavGoalOutcome & outcome);

  // Connection dying is a deadman release: SAFE_STOP, not a silent timeout.
  void on_connection_closed(const SessionId & session_id, int64_t now_ns);

  Role role_of(const SessionId & session_id) const;
  // Sessions that completed `auth` and may receive telemetry.  The node uses
  // this to start a fresh state/map snapshot after reconnect and to stamp each
  // message with the session's role.
  std::vector<std::pair<SessionId, Role>> authenticated_sessions() const;
  bool has_session(const SessionId & session_id) const {return find(session_id) != nullptr;}
  ControlArbiter & arbiter() {return arbiter_;}
  const ControlArbiter & arbiter() const {return arbiter_;}

private:
  struct Session
  {
    SessionId id;
    SendFn send;
    bool authenticated = false;
    bool unverified = false;
    Role role = Role::kNone;
    std::string controller_id;
    int64_t expires_at_unix = 0;
  };

  struct PendingTakeover
  {
    SessionId connection_id;
    std::string request_id;
    std::string controller_id;
    int64_t deadline_ns = 0;
  };

  Session * find(const SessionId & session_id);
  const Session * find(const SessionId & session_id) const;
  void reply(const Session & session, const Reply & reply);
  void fail(
    const Session & session, const ControlEvent & event, const std::string & code,
    const std::string & detail = "");
  void send_state(const Session & session, const std::string & type);
  void handle_auth(const Session & session, const ControlEvent & event);
  void handle_takeover(const Session & session, const ControlEvent & event, int64_t now_ns);
  void pump_takeover(int64_t now_ns);
  void handle_release(const Session & session, const ControlEvent & event, int64_t now_ns);
  void handle_recover(const Session & session, const ControlEvent & event, int64_t now_ns);
  void handle_estop(const Session & session, const ControlEvent & event, int64_t now_ns);
  void handle_rearm(const Session & session, const ControlEvent & event, int64_t now_ns);
  void handle_force_release(const Session & session, const ControlEvent & event, int64_t now_ns);
  void handle_status(const Session & session, const ControlEvent & event, int64_t now_ns);
  void handle_nav_goal(const Session & session, const ControlEvent & event, int64_t now_ns);
  void handle_nav_cancel(const Session & session, const ControlEvent & event, int64_t now_ns);
  void handle_media_action(const Session & session, const ControlEvent & event);
  void send_nav_goal_result(
    const Session & session, const std::string & request_id, const NavGoalOutcome & outcome);
  bool session_owns_authority(const Session & session) const;
  // Runs the Nav2 cancel for a takeover that just entered the gate.
  void request_nav_cancel(int64_t now_ns);

  ControlArbiter & arbiter_;
  ControllerSessionConfig config_;
  WallClockFn wall_clock_ns_;
  std::map<SessionId, Session> sessions_;
  PendingTakeover pending_;
  // Deferred `nav_goal_request` pairings, keyed by the token handed to the node.
  struct PendingNavGoal
  {
    SessionId connection_id;
    std::string request_id;
    int waypoint_count = 0;
  };
  std::map<uint64_t, PendingNavGoal> pending_nav_goals_;
  uint64_t next_nav_goal_token_ = 1;
  int64_t arbiter_last_now_ns_ = 0;
  std::string last_broadcast_mode_;
  std::string last_broadcast_reason_;
};
}  // namespace robot_webrtc::control
