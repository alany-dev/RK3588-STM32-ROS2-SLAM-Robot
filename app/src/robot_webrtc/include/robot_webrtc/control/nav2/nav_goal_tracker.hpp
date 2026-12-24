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

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "robot_webrtc/control/nav2/nav_cancel_tracker.hpp"

namespace robot_webrtc::control
{
// One entry of a Nav2 action status stream, reduced to what the goal policy
// needs.  "active" groups ACCEPTED, EXECUTING and CANCELING: while any of them
// holds, Nav2 may still be driving the base.
struct NavGoalStatusRecord
{
  std::string goal_id;
  bool active = false;
  int64_t stamp_ns = 0;
};

// Single authoritative view over every Nav2 goal, whichever client started it
// (Web through the Data node, RViz, or any local tool).  Ticket 15 needs three
// decisions from one place:
//
// * the busy gate that refuses a second `nav_goal_request`;
// * which goals have to be retired while Nav2 does not hold motion authority,
//   including a goal that appears *after* the robot already left AUTO;
// * which goal id to echo into `telemetry-state.nav`.
//
// Pure state: no ROS types, no action clients, so the policy is unit tested
// without a simulator.
class NavGoalTracker
{
public:
  // Replaces the tracked goals of one action with the newest status array of
// that action.  A terminal entry retires a goal the node accepted before it
  // ever saw an active entry for it.
  void update_action_status(
    NavCancelTracker::Action action, const std::vector<NavGoalStatusRecord> & records);

  // A Web goal the Data node sent was accepted by the action server.  It
  // counts as active until a terminal status or mark_goal_terminal().
  void web_goal_accepted(const std::string & goal_id);
  void mark_goal_terminal(const std::string & goal_id);

  // `/goal_pose` observed: Nav2 reports the resulting action goal a moment
  // later, so the grace window keeps it visible (and busy) until it does.
  void rviz_goal_pending(int64_t now_ns);
  void expire_pending(int64_t now_ns, int64_t timeout_ns);

  // Records who holds motion authority this tick.  A goal that is active (or
  // pending) while Nav2 does not hold authority is registered for forced
  // retirement, and retirement survives the release back to AUTO: the goal that
  // appeared during REMOTE is cancelled rather than revived.
  void note_authority(bool nav2_authority);

  bool has_active_goal() const;
  bool has_pending_rviz_goal() const;
  std::vector<std::string> active_goal_ids() const;
  std::string newest_active_goal_id() const;

  // True when a retire cancel is due: first sight of a goal that must go, a new
  // goal appearing, or the repeat interval elapsed while one refuses to retire.
  bool cancel_due(int64_t now_ns, int64_t repeat_ns) const;
  void cancel_issued(int64_t now_ns);

private:
  static std::size_t action_index(NavCancelTracker::Action action);
  // Goals that are active now and owed a cancellation.
  std::set<std::string> pending_retirement() const;

  std::array<std::map<std::string, int64_t>, 2> active_by_action_;
  std::set<std::string> web_goals_;
  std::set<std::string> retiring_;
  // The authority recorded by the latest note_authority(): while Nav2 does not
  // hold it, a goal that shows up is registered for retirement on sight.
  bool nav2_authority_ = true;
  bool rviz_pending_ = false;
  bool rviz_retiring_ = false;
  int64_t rviz_pending_ns_ = 0;
  bool cancel_issued_ = false;
  int64_t last_cancel_ns_ = 0;
  std::set<std::string> last_canceled_;
};
}  // namespace robot_webrtc::control
