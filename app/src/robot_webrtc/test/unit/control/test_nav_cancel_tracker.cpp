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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "robot_webrtc/control/nav2/nav_cancel_tracker.hpp"

// Criterion ②: a takeover may not hand authority to the browser while a Nav2
// goal is still alive.  `ready()` is the whole gate, so every way it can stay
// shut (a server that has not answered, a goal still CANCELING, a refusal) is
// a test here.
namespace
{
using robot_webrtc::control::NavCancelTracker;

constexpr auto kPose = NavCancelTracker::Action::kNavigateToPose;
constexpr auto kThrough = NavCancelTracker::Action::kNavigateThroughPoses;

TEST(NavCancelTrackerTest, StartsClosedAndOpensOnlyWhenBothActionsAnswer)
{
  NavCancelTracker tracker;
  EXPECT_FALSE(tracker.active());
  EXPECT_FALSE(tracker.ready());

  tracker.begin();
  EXPECT_TRUE(tracker.active());
  EXPECT_FALSE(tracker.ready()) << "a gate with no answer must stay shut";

  tracker.record_response(kPose, true, {});
  EXPECT_FALSE(tracker.answered_all());
  EXPECT_FALSE(tracker.ready()) << "one server may not open the gate alone";

  tracker.record_response(kThrough, true, {});
  EXPECT_TRUE(tracker.answered_all());
  EXPECT_TRUE(tracker.ready());
}

TEST(NavCancelTrackerTest, AListedGoalKeepsTheGateShutUntilItIsTerminal)
{
  NavCancelTracker tracker;
  tracker.begin();
  tracker.record_response(kPose, true, {"goal-a"});
  tracker.record_response(kThrough, true, {});
  EXPECT_FALSE(tracker.ready()) << "accepted is not the same as retired";

  // CANCELING and EXECUTING are not terminal: the robot is still braking.
  tracker.observe_status(kPose, "goal-a", false);
  EXPECT_FALSE(tracker.ready());

  tracker.observe_status(kPose, "goal-a", true);
  EXPECT_TRUE(tracker.ready());
}

TEST(NavCancelTrackerTest, AGoalThatWentTerminalBeforeTheAnswerCountsAsGone)
{
  // Nav2 can retire a goal while the cancel request is still in flight; the
  // response then names a goal that is already terminal.
  NavCancelTracker tracker;
  tracker.begin();
  tracker.observe_status(kPose, "goal-a", true);
  tracker.observe_status(kThrough, "goal-b", true);
  tracker.record_response(kPose, true, {"goal-a"});
  tracker.record_response(kThrough, true, {"goal-b"});
  EXPECT_TRUE(tracker.ready());
}

TEST(NavCancelTrackerTest, RefusalFailsTheGateInsteadOfWaitingForTheDeadline)
{
  NavCancelTracker tracker;
  tracker.begin();
  tracker.record_response(kPose, false, {});
  EXPECT_TRUE(tracker.refused());
  EXPECT_FALSE(tracker.ready());
  // The other server answering cannot undo a refusal.
  tracker.record_response(kThrough, true, {});
  EXPECT_TRUE(tracker.refused());
  EXPECT_FALSE(tracker.ready());
}

TEST(NavCancelTrackerTest, StatusBeforeBeginIsIgnoredAndBeginResetsTheGate)
{
  NavCancelTracker tracker;
  tracker.observe_status(kPose, "stale", true);
  EXPECT_FALSE(tracker.active());

  tracker.begin();
  tracker.record_response(kPose, true, {"goal-a"});
  tracker.record_response(kThrough, true, {});
  EXPECT_FALSE(tracker.ready());

  // A second takeover must re-earn both answers: the old goal is not evidence
  // that the new cancel was acknowledged.
  tracker.begin();
  EXPECT_FALSE(tracker.answered_all());
  EXPECT_FALSE(tracker.ready());
}

TEST(NavCancelTrackerTest, DuplicateResponsesAreIdempotent)
{
  NavCancelTracker tracker;
  tracker.begin();
  tracker.record_response(kPose, true, {"goal-a"});
  tracker.record_response(kPose, true, {"goal-a"});
  tracker.record_response(kThrough, true, {});
  tracker.observe_status(kPose, "goal-a", true);
  EXPECT_TRUE(tracker.ready());
}
}  // namespace
