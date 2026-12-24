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
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <action_msgs/msg/goal_status_array.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>

#include "robot_webrtc/control/arbiter/control_arbiter.hpp"
#include "robot_webrtc/control/nav2/nav_cancel_tracker.hpp"
#include "robot_webrtc/control/nav2/nav_goal_tracker.hpp"
#include "robot_webrtc/control/protocol/control_protocol.hpp"
#include "robot_webrtc/control/session/control_session.hpp"
#include "robot_webrtc/control/telemetry/telemetry_state.hpp"

// Node-layer adapter for ticket 15.  Web target/cruise goals reach Nav2 through
// the Data node action clients, and every Nav2 goal - Web, RViz or any local
// client - is arbitrated against the motion-authority state: outside AUTO an
// active or newly appearing goal is retired, and retirement survives the
// release back to AUTO so a handover never revives an old goal.
//
// The status subscriptions, the periodic tick and the action-client callbacks
// all run on the node executor, so the state here has one owner.
namespace robot_webrtc::control
{
struct NavGoalServiceConfig
{
  std::string frame_id = "map";
  // Seconds a dispatched Web goal may wait for the action server to answer
  // before the paired `nav_goal_result` reports a timeout.
  double action_response_timeout_s = 5.0;
  // Repeat interval for forced retirement of an active goal.
  double retire_repeat_s = 0.25;
  // `/goal_pose` grace: Nav2 reports the resulting action goal a moment later.
  double pending_grace_s = 2.0;
};

class NavGoalService
{
public:
  using Navigate = nav2_msgs::action::NavigateToPose;
  using NavigateThrough = nav2_msgs::action::NavigateThroughPoses;
  using NavigateClient = rclcpp_action::Client<Navigate>;
  using NavigateThroughClient = rclcpp_action::Client<NavigateThrough>;
  // Delivers the paired `nav_goal_result`; the node forwards it to the session
  // manager (keyed by the dispatch token) so it leaves on the originating
  // DataChannel.
  using CompleteFn =
    std::function<void (uint64_t token, const NavGoalOutcome &)>;
  // Echo of an accepted Web route into telemetry-state.nav.
  using EchoFn = std::function<void (
        const std::vector<TelemetryPoint> & waypoints, const std::string & goal_id)>;
  using IndexFn = std::function<void (int waypoint_index)>;

  NavGoalService(
    rclcpp::Node & node, const NavGoalServiceConfig & config,
    std::shared_ptr<NavigateClient> navigate_client,
    std::shared_ptr<NavigateThroughClient> through_client);

  void set_hooks(CompleteFn complete, EchoFn echo, IndexFn index);

  // One Nav2 action status stream (`<action>/_action/status`).
  void observe_status(
    NavCancelTracker::Action action, const action_msgs::msg::GoalStatusArray & message);
  // `/goal_pose` observed: an RViz target Nav2 will report a moment later.
  void note_goal_pose(int64_t now_ns);

  // Busy gate for a new Web request: an active goal or a dispatch in flight.
  bool busy() const;
  std::string nav_state() const {return current_state_;}
  std::string active_goal_id() const {return current_goal_id_;}

  // Starts the asynchronous dispatch of an accepted Web route.  The paired
  // `nav_goal_result` arrives through the completion hook when Nav2 answers the
  // goal request, or as a timeout from tick().
  NavGoalOutcome dispatch(
    const NavGoalRequestInfo & request, uint64_t token, int64_t now_ns);
  // Web `nav_cancel_request`: issue cancel-all and report the snapshot.
  NavCancelOutcome cancel_now(int64_t now_ns);

  // Periodic: pending expiry, authority bookkeeping, forced retirement.
  void tick(int64_t now_ns, const ControlState & state);

private:
  struct Pending
  {
    std::string request_id;
    int waypoint_count = 0;
    int64_t deadline_ns = 0;
  };

  void issue_retire_cancel(int64_t now_ns);
  void complete(uint64_t token, const NavGoalOutcome & outcome);

  rclcpp::Node & node_;
  NavGoalServiceConfig config_;
  std::shared_ptr<NavigateClient> navigate_client_;
  std::shared_ptr<NavigateThroughClient> through_client_;
  NavGoalTracker tracker_;
  std::map<uint64_t, Pending> pending_;
  std::string current_goal_id_;
  std::string current_state_ = "idle";
  // The route a feedback callback maps to `current_index`.
  std::vector<NavPose> route_poses_;
  std::string route_goal_id_;
  int route_index_ = 0;
  CompleteFn complete_;
  EchoFn echo_;
  IndexFn index_;
};
}  // namespace robot_webrtc::control
