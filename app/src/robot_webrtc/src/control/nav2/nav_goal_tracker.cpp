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
#include "robot_webrtc/control/nav2/nav_goal_tracker.hpp"

#include <utility>

namespace robot_webrtc::control
{
std::size_t NavGoalTracker::action_index(NavCancelTracker::Action action)
{
  return static_cast<std::size_t>(action);
}

void NavGoalTracker::update_action_status(
  NavCancelTracker::Action action, const std::vector<NavGoalStatusRecord> & records)
{
  std::map<std::string, int64_t> active;
  for (const NavGoalStatusRecord & record : records) {
    if (record.goal_id.empty()) {
      continue;
    }
    if (record.active) {
      const auto existing = active.find(record.goal_id);
      if (existing == active.end() || record.stamp_ns >= existing->second) {
        active[record.goal_id] = record.stamp_ns;
      }
      if (rviz_pending_) {
        // Nav2 reported a goal: the `/goal_pose` grace window is served.
        rviz_pending_ = false;
      }
    } else {
      // A terminal status retires the goal even when the node never observed
      // an active entry for it.
      web_goals_.erase(record.goal_id);
      retiring_.erase(record.goal_id);
    }
  }
  active_by_action_[action_index(action)] = std::move(active);
  if (!nav2_authority_) {
    // The goal appeared while Nav2 had no motion authority: register it for
    // retirement now, not only when the next tick notices it.
    for (const std::string & goal_id : active_goal_ids()) {
      retiring_.insert(goal_id);
    }
  }
}

void NavGoalTracker::web_goal_accepted(const std::string & goal_id)
{
  if (!goal_id.empty()) {
    web_goals_.insert(goal_id);
  }
}

void NavGoalTracker::mark_goal_terminal(const std::string & goal_id)
{
  web_goals_.erase(goal_id);
  retiring_.erase(goal_id);
  for (auto & by_action : active_by_action_) {
    by_action.erase(goal_id);
  }
}

void NavGoalTracker::rviz_goal_pending(int64_t now_ns)
{
  rviz_pending_ = true;
  rviz_pending_ns_ = now_ns;
  if (!nav2_authority_) {
    rviz_retiring_ = true;
  }
}

void NavGoalTracker::expire_pending(int64_t now_ns, int64_t timeout_ns)
{
  if (rviz_pending_ && timeout_ns > 0 && now_ns - rviz_pending_ns_ >= timeout_ns) {
    rviz_pending_ = false;
  }
}

void NavGoalTracker::note_authority(bool nav2_authority)
{
  nav2_authority_ = nav2_authority;
  if (nav2_authority) {
    // Nav2 holds the authority: nothing here is owed a cancellation.  Goals
    // registered while it did not stay registered, so a release back to AUTO
    // never revives them.
    return;
  }
  for (const std::string & goal_id : active_goal_ids()) {
    retiring_.insert(goal_id);
  }
  if (rviz_pending_) {
    rviz_retiring_ = true;
  }
}

bool NavGoalTracker::has_active_goal() const
{
  if (rviz_pending_ || !web_goals_.empty()) {
    return true;
  }
  for (const auto & by_action : active_by_action_) {
    if (!by_action.empty()) {
      return true;
    }
  }
  return false;
}

bool NavGoalTracker::has_pending_rviz_goal() const
{
  return rviz_pending_;
}

std::vector<std::string> NavGoalTracker::active_goal_ids() const
{
  std::set<std::string> ids;
  for (const auto & by_action : active_by_action_) {
    for (const auto & entry : by_action) {
      ids.insert(entry.first);
    }
  }
  ids.insert(web_goals_.begin(), web_goals_.end());
  return std::vector<std::string>(ids.begin(), ids.end());
}

std::string NavGoalTracker::newest_active_goal_id() const
{
  std::string best;
  int64_t best_stamp = 0;
  for (const auto & by_action : active_by_action_) {
    for (const auto & entry : by_action) {
      if (best.empty() || entry.second > best_stamp) {
        best = entry.first;
        best_stamp = entry.second;
      }
    }
  }
  if (!best.empty()) {
    return best;
  }
  if (!web_goals_.empty()) {
    return *web_goals_.rbegin();
  }
  return std::string();
}

std::set<std::string> NavGoalTracker::pending_retirement() const
{
  std::set<std::string> out;
  for (const std::string & goal_id : active_goal_ids()) {
    if (retiring_.count(goal_id) != 0) {
      out.insert(goal_id);
    }
  }
  return out;
}

bool NavGoalTracker::cancel_due(int64_t now_ns, int64_t repeat_ns) const
{
  const std::set<std::string> targets = pending_retirement();
  // A `/goal_pose` that arrived while Nav2 had no authority is cancelled as
  // soon as it is identified, so the unidentified pending target still owes a
  // cancel-all of its own.
  const bool owed = !targets.empty() || (rviz_retiring_ && rviz_pending_);
  if (!owed) {
    return false;
  }
  if (!cancel_issued_) {
    return true;
  }
  if (targets != last_canceled_) {
    return true;
  }
  return repeat_ns > 0 && now_ns - last_cancel_ns_ >= repeat_ns;
}

void NavGoalTracker::cancel_issued(int64_t now_ns)
{
  last_canceled_ = pending_retirement();
  last_cancel_ns_ = now_ns;
  cancel_issued_ = true;
  if (rviz_retiring_ && !rviz_pending_) {
    rviz_retiring_ = false;
  }
}
}  // namespace robot_webrtc::control
