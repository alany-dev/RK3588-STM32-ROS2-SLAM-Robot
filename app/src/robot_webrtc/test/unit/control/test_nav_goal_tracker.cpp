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
#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

#include "robot_webrtc/control/nav2/nav_goal_tracker.hpp"

// Ticket 15 criteria ② and ③: any Nav2 goal, Web or RViz, is active for the
// busy gate, and a goal that appears while Nav2 does not hold motion authority
// is marked for retirement - including one that appears *after* the robot
// already left AUTO, and including the window after the release back to AUTO.
namespace
{
using robot_webrtc::control::NavCancelTracker;
using robot_webrtc::control::NavGoalStatusRecord;
using robot_webrtc::control::NavGoalTracker;

constexpr auto kPose = NavCancelTracker::Action::kNavigateToPose;
constexpr auto kThrough = NavCancelTracker::Action::kNavigateThroughPoses;
constexpr int64_t kMs = 1'000'000;

NavGoalStatusRecord active(const std::string & id, int64_t stamp_ms = 1)
{
  return NavGoalStatusRecord{id, true, stamp_ms * kMs};
}

NavGoalStatusRecord terminal(const std::string & id, int64_t stamp_ms = 1)
{
  return NavGoalStatusRecord{id, false, stamp_ms * kMs};
}
}  // namespace

TEST(NavGoalTrackerTest, NoGoalMeansIdleAndNotBusy)
{
  NavGoalTracker tracker;
  EXPECT_FALSE(tracker.has_active_goal());
  EXPECT_TRUE(tracker.active_goal_ids().empty());
  EXPECT_FALSE(tracker.cancel_due(1000 * kMs, 250 * kMs));
}

TEST(NavGoalTrackerTest, StatusFromEitherActionMakesTheGateBusy)
{
  NavGoalTracker tracker;
  tracker.update_action_status(kPose, {active("pose-1")});
  EXPECT_TRUE(tracker.has_active_goal());
  EXPECT_EQ(tracker.newest_active_goal_id(), "pose-1");
  tracker.update_action_status(kPose, {terminal("pose-1")});
  EXPECT_FALSE(tracker.has_active_goal());
  tracker.update_action_status(kThrough, {active("route-1")});
  EXPECT_TRUE(tracker.has_active_goal());
  EXPECT_EQ(tracker.newest_active_goal_id(), "route-1");
}

TEST(NavGoalTrackerTest, WebGoalIsActiveBeforeItsStatusArrivesAndRetiresOnTerminal)
{
  NavGoalTracker tracker;
  tracker.web_goal_accepted("web-1");
  EXPECT_TRUE(tracker.has_active_goal());
  // The action status reports the same goal: the id is deduplicated, not
  // counted twice.
  tracker.update_action_status(kPose, {active("web-1")});
  EXPECT_EQ(tracker.active_goal_ids().size(), 1u);
  tracker.update_action_status(kPose, {terminal("web-1")});
  EXPECT_FALSE(tracker.has_active_goal());
}

TEST(NavGoalTrackerTest, GoalSeenOutsideAutoIsOwedACancellation)
{
  NavGoalTracker tracker;
  // Nav2 holds authority: an active goal is expected and must not be touched.
  tracker.note_authority(true);
  tracker.update_action_status(kPose, {active("goal-1")});
  EXPECT_FALSE(tracker.cancel_due(0, 250 * kMs));

  // Takeover: authority leaves AUTO while the goal is still active.
  tracker.note_authority(false);
  EXPECT_TRUE(tracker.cancel_due(100 * kMs, 250 * kMs));
  tracker.cancel_issued(100 * kMs);
  EXPECT_FALSE(tracker.cancel_due(200 * kMs, 250 * kMs));
  // Refusal to retire repeats on the configured interval, not every tick.
  EXPECT_TRUE(tracker.cancel_due(350 * kMs, 250 * kMs));
  tracker.cancel_issued(350 * kMs);
  EXPECT_FALSE(tracker.cancel_due(500 * kMs, 250 * kMs));
}

TEST(NavGoalTrackerTest, AGoalAppearingAfterRemoteIsCancelledInRemote)
{
  NavGoalTracker tracker;
  // No goal at all when REMOTE started, so nothing was cancelled on entry.
  tracker.note_authority(false);
  EXPECT_FALSE(tracker.cancel_due(0, 250 * kMs));
  // RViz pushes a goal into Nav2 while the browser drives.
  tracker.update_action_status(kPose, {active("rviz-1")});
  EXPECT_TRUE(tracker.cancel_due(100 * kMs, 250 * kMs));
  tracker.cancel_issued(100 * kMs);
  tracker.update_action_status(kPose, {terminal("rviz-1")});
  EXPECT_FALSE(tracker.has_active_goal());
}

TEST(NavGoalTrackerTest, ReleaseToAutoDoesNotReviveAGoalThatAppearedDuringRemote)
{
  NavGoalTracker tracker;
  tracker.note_authority(false);
  tracker.update_action_status(kThrough, {active("late-1", 5)});
  EXPECT_TRUE(tracker.cancel_due(100 * kMs, 250 * kMs));
  // The operator releases before Nav2 has retired it: AUTO returns, but the
  // late goal is still owed a cancellation.
  tracker.note_authority(true);
  EXPECT_TRUE(tracker.cancel_due(200 * kMs, 250 * kMs));
  tracker.cancel_issued(200 * kMs);
  EXPECT_FALSE(tracker.cancel_due(300 * kMs, 250 * kMs));
  // The goal remaining active keeps AUTO busy: a new Web request is refused.
  EXPECT_TRUE(tracker.has_active_goal());
  tracker.update_action_status(kThrough, {terminal("late-1", 7)});
  EXPECT_FALSE(tracker.cancel_due(400 * kMs, 250 * kMs));
}

TEST(NavGoalTrackerTest, PendingRvizGoalIsBusyUntilNav2ReportsOrGraceExpires)
{
  NavGoalTracker tracker;
  tracker.rviz_goal_pending(0);
  EXPECT_TRUE(tracker.has_active_goal());
  EXPECT_TRUE(tracker.has_pending_rviz_goal());
  tracker.expire_pending(500 * kMs, 2000 * kMs);
  EXPECT_TRUE(tracker.has_pending_rviz_goal());
  // Before the grace expires, an unrelated status stream entry means Nav2 got
  // the goal after all and the pending marker is no longer needed.
  tracker.update_action_status(kPose, {active("rviz-1")});
  EXPECT_FALSE(tracker.has_pending_rviz_goal());
  EXPECT_TRUE(tracker.has_active_goal());
}

TEST(NavGoalTrackerTest, PendingRvizGoalDuringRemoteIsCancelledWhenIdentified)
{
  NavGoalTracker tracker;
  tracker.note_authority(false);
  tracker.rviz_goal_pending(0);
  EXPECT_TRUE(tracker.cancel_due(50 * kMs, 250 * kMs));
  tracker.cancel_issued(50 * kMs);
  // The action goal identified in Nav2: the pending one is now a concrete id
  // and a fresh cancel is owed for it.
  tracker.update_action_status(kPose, {active("rviz-2")});
  EXPECT_TRUE(tracker.cancel_due(60 * kMs, 250 * kMs));
  tracker.cancel_issued(60 * kMs);
  EXPECT_FALSE(tracker.cancel_due(70 * kMs, 250 * kMs));
}

TEST(NavGoalTrackerTest, NewestGoalWinsAndTerminalStatusRetiresEveryEntry)
{
  NavGoalTracker tracker;
  tracker.update_action_status(kPose, {active("old", 1), active("new", 5)});
  EXPECT_EQ(tracker.newest_active_goal_id(), "new");
  const std::vector<std::string> ids = tracker.active_goal_ids();
  EXPECT_EQ(ids.size(), 2u);
  EXPECT_TRUE(std::find(ids.begin(), ids.end(), "old") != ids.end());
  tracker.mark_goal_terminal("new");
  EXPECT_EQ(tracker.newest_active_goal_id(), "old");
}
