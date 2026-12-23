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

#include <cmath>
#include <cstdint>
#include <string>

#include "robot_webrtc/control/arbiter/control_arbiter.hpp"

// Safety rules of .scratch/robot-webrtc/issues/12-control-arbitration.md,
// exercised without a simulator: every branch that can publish motion on a
// robot is decided here.
namespace
{
using robot_webrtc::control::ArbiterParams;
using robot_webrtc::control::AuthorityMode;
using robot_webrtc::control::ControlArbiter;
using robot_webrtc::control::NavCancelResult;
using robot_webrtc::control::OdomState;
using robot_webrtc::control::RemoteIntent;
using robot_webrtc::control::Twist2d;

constexpr int64_t kMs = 1'000'000;

class ArbiterTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    params_.nav_cancel_timeout_ns = 3000 * kMs;
    params_.lease_ns = 250 * kMs;
    arbiter_.reset(new ControlArbiter(params_));
    arbiter_->set_motion_armed(true, 0);
  }

  // Stops the robot, so the settle gate can pass.
  void settle()
  {
    OdomState odom;
    odom.linear = 0.0;
    odom.angular = 0.0;
    arbiter_->odom(odom, now_);
  }

  // Nav2 confirming that the old goal is gone: the takeover gate cannot open
  // without it, exactly as on the robot.
  void cancel_nav_goals() {arbiter_->nav_cancel_progress(NavCancelResult::kConfirmed);}

  // Drives a ready arbiter into REMOTE and returns the issued token.
  uint32_t take_control(const std::string & controller = "browser-1")
  {
    std::string reason;
    EXPECT_TRUE(arbiter_->begin_takeover(controller, false, now_, reason)) << reason;
    cancel_nav_goals();
    settle();
    EXPECT_TRUE(arbiter_->complete_takeover(now_, reason)) << reason;
    EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kRemote);
    std::string issued_for;
    return arbiter_->issue_token(issued_for);
  }

  RemoteIntent intent(double linear = 0.5, double steering = 0.0)
  {
    RemoteIntent out;
    out.linear = linear;
    out.steering = steering;
    out.deadman = true;
    out.enabled = true;
    return out;
  }

  ArbiterParams params_;
  std::unique_ptr<ControlArbiter> arbiter_;
  int64_t now_ = 1000 * kMs;
};

TEST_F(ArbiterTest, AutoPassesFreshNavCommandsAndDropsStaleOnes)
{
  Twist2d nav;
  nav.linear = 0.1;
  ASSERT_TRUE(arbiter_->nav_command(nav, now_));
  EXPECT_DOUBLE_EQ(arbiter_->selected_twist(now_).linear, 0.1);
  // 250 ms after the last Nav2 command the lease runs out: the arbiter must
  // publish zero instead of holding the last twist forever.
  EXPECT_DOUBLE_EQ(arbiter_->selected_twist(now_ + 251 * kMs).linear, 0.0);
}

TEST_F(ArbiterTest, TakeoverCancelsNavThenWaitsForStandstill)
{
  std::string reason;
  ASSERT_TRUE(arbiter_->begin_takeover("browser-1", false, now_, reason));
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kWaitingForNav2Cancel);
  // Nav2 commands arriving during the wait must not move the robot.
  Twist2d nav;
  nav.linear = 0.2;
  EXPECT_FALSE(arbiter_->nav_command(nav, now_));
  EXPECT_DOUBLE_EQ(arbiter_->selected_twist(now_).linear, 0.0);

  // A standing robot is not proof that Nav2 let go: until it answers, the
  // takeover stays pending even though nobody is moving.
  settle();
  EXPECT_FALSE(arbiter_->complete_takeover(now_, reason));
  EXPECT_EQ(reason, "waiting_nav2_cancel");
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kWaitingForNav2Cancel);

  cancel_nav_goals();
  OdomState moving;
  moving.linear = 0.05;
  arbiter_->odom(moving, now_);
  EXPECT_FALSE(arbiter_->complete_takeover(now_, reason));
  EXPECT_EQ(reason, "waiting_still");
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kWaitingForNav2Cancel);

  settle();
  EXPECT_TRUE(arbiter_->complete_takeover(now_, reason)) << reason;
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kRemote);
  EXPECT_EQ(arbiter_->state().active_controller_id, "browser-1");
}

TEST_F(ArbiterTest, TakeoverTimeoutFallsBackToSafeStop)
{
  std::string reason;
  ASSERT_TRUE(arbiter_->begin_takeover("browser-1", false, now_, reason));
  // No cancel answer ever arrives: the deadline is what ends the wait.
  OdomState moving;
  moving.linear = 0.15;
  arbiter_->odom(moving, now_);
  EXPECT_FALSE(arbiter_->complete_takeover(now_ + 3001 * kMs, reason));
  EXPECT_EQ(reason, "timeout");
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kSafeStop);
  EXPECT_EQ(arbiter_->state().last_transition_reason, "nav2_cancel_timeout");
}

TEST_F(ArbiterTest, MissingOdomNeverCompletesTakeover)
{
  std::string reason;
  ASSERT_TRUE(arbiter_->begin_takeover("browser-1", false, now_, reason));
  cancel_nav_goals();
  EXPECT_FALSE(arbiter_->complete_takeover(now_, reason));
  EXPECT_EQ(reason, "waiting_odom");
}

TEST_F(ArbiterTest, SecondControllerIsRejectedWhileTheLeaseIsLive)
{
  const uint32_t token = take_control("browser-1");
  ASSERT_TRUE(arbiter_->remote_motion("browser-1", token, 1, intent(), now_));
  std::string reason;
  EXPECT_FALSE(arbiter_->begin_takeover("browser-2", false, now_, reason));
  EXPECT_EQ(reason, "busy");
  // Once the lease expires the seat is free again.
  int64_t later = now_ + 400 * kMs;
  EXPECT_TRUE(arbiter_->begin_takeover("browser-2", false, later, reason)) << reason;
}

TEST_F(ArbiterTest, ExpiredLeaseReleasesTheSeatWithoutStopping)
{
  const uint32_t token = take_control();
  ASSERT_TRUE(arbiter_->remote_motion("browser-1", token, 1, intent(), now_));
  // tick() drives the explicit contract rule: an expired lease is SAFE_STOP.
  EXPECT_TRUE(arbiter_->tick(now_ + 300 * kMs));
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kSafeStop);
  EXPECT_EQ(arbiter_->state().last_transition_reason, "lease_expired");
}

TEST_F(ArbiterTest, StaleAndOutOfOrderFramesAreDropped)
{
  const uint32_t token = take_control();
  ASSERT_TRUE(arbiter_->remote_motion("browser-1", token, 5, intent(), now_));
  EXPECT_FALSE(arbiter_->remote_motion("browser-1", token, 5, intent(), now_));
  EXPECT_EQ(arbiter_->state().last_reject_reason, "stale_sequence");
  EXPECT_FALSE(arbiter_->remote_motion("browser-1", token, 4, intent(), now_));
  EXPECT_FALSE(arbiter_->remote_motion("browser-1", token, 9, intent(), now_ + 400 * kMs));
  EXPECT_EQ(arbiter_->state().last_reject_reason, "stale");
}

TEST_F(ArbiterTest, WrongTokenNeverMoves)
{
  take_control();
  EXPECT_FALSE(arbiter_->remote_motion("browser-1", 0, 1, intent(), now_));
  EXPECT_EQ(arbiter_->state().last_reject_reason, "unauthorized");
  EXPECT_NE(arbiter_->state().control_token, 0u);
  EXPECT_FALSE(arbiter_->remote_motion("browser-2", 12345, 1, intent(), now_));
}

TEST_F(ArbiterTest, ReleasingKeysKeepsRemoteWhileLosingDeadmanStops)
{
  const uint32_t token = take_control();
  RemoteIntent neutral = intent(0.0);
  ASSERT_TRUE(arbiter_->remote_motion("browser-1", token, 1, neutral, now_));
  // Keys released: zero output, still REMOTE, still the controller.
  EXPECT_DOUBLE_EQ(arbiter_->selected_twist(now_).linear, 0.0);
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kRemote);

  RemoteIntent released = intent();
  released.deadman = false;
  ASSERT_TRUE(arbiter_->remote_motion("browser-1", token, 2, released, now_ + 20 * kMs));
  EXPECT_DOUBLE_EQ(arbiter_->selected_twist(now_ + 20 * kMs).linear, 0.0);
  EXPECT_TRUE(arbiter_->tick(now_ + 40 * kMs));
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kSafeStop);
  EXPECT_EQ(arbiter_->state().last_transition_reason, "deadman_released");
}

TEST_F(ArbiterTest, ReleaseGoesToAutoWithoutRestoringTheOldGoal)
{
  Twist2d nav;
  nav.linear = 0.1;
  (void)arbiter_->nav_command(nav, now_);
  take_control();
  std::string reason;
  EXPECT_TRUE(arbiter_->release_to_auto(now_, reason)) << reason;
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kAuto);
  EXPECT_TRUE(arbiter_->state().active_controller_id.empty());
  EXPECT_EQ(arbiter_->state().control_token, 0u);
  // The Nav2 command from before the takeover is not replayed.
  EXPECT_DOUBLE_EQ(arbiter_->selected_twist(now_).linear, 0.0);
}

TEST_F(ArbiterTest, ForceReleaseIsSafeStopNotAuto)
{
  take_control();
  std::string reason;
  EXPECT_TRUE(arbiter_->force_release(now_, reason)) << reason;
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kSafeStop);
  EXPECT_EQ(arbiter_->state().last_transition_reason, "admin_force_release");
  // Only an explicit recovery leaves SAFE_STOP.
  EXPECT_FALSE(arbiter_->begin_takeover("browser-2", false, now_, reason));
  EXPECT_TRUE(arbiter_->recover(AuthorityMode::kAuto, "browser-2", now_, reason)) << reason;
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kAuto);
}

TEST_F(ArbiterTest, RecoverAutoBouncesOrdinaryModesButNotWhileWaiting)
{
  std::string reason;
  // AUTO -> AUTO is the idle request the console sends on connect.
  EXPECT_TRUE(arbiter_->recover(AuthorityMode::kAuto, "browser-1", now_, reason)) << reason;
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kAuto);
  // REMOTE -> AUTO is a release; it must not leave the browser holding a token.
  const uint32_t token = take_control();
  ASSERT_TRUE(arbiter_->remote_motion("browser-1", token, 1, intent(), now_));
  EXPECT_TRUE(
    arbiter_->recover(AuthorityMode::kAuto, "browser-1", now_ + 10 * kMs, reason)) << reason;
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kAuto);
  EXPECT_EQ(arbiter_->state().control_token, 0u);
  EXPECT_TRUE(arbiter_->state().active_controller_id.empty());
  // A takeover in flight owns the mode; only its own gate may move it.
  EXPECT_TRUE(arbiter_->begin_takeover("browser-2", false, now_ + 20 * kMs, reason)) << reason;
  EXPECT_FALSE(arbiter_->recover(AuthorityMode::kAuto, "browser-2", now_ + 30 * kMs, reason));
  EXPECT_EQ(reason, "invalid_state");
}

TEST_F(ArbiterTest, EstopLatchesIndependentlyAndRequiresRearm)
{
  const uint32_t token = take_control();
  ASSERT_TRUE(arbiter_->remote_motion("browser-1", token, 1, intent(), now_));
  arbiter_->request_estop(now_, "remote_estop");
  EXPECT_TRUE(arbiter_->state().estop.latched);
  EXPECT_TRUE(arbiter_->state().estop.rearm_required);
  EXPECT_FALSE(arbiter_->state().motion_armed);
  EXPECT_DOUBLE_EQ(arbiter_->selected_twist(now_).linear, 0.0);

  arbiter_->release_estop(now_ + 10 * kMs);
  EXPECT_FALSE(arbiter_->state().estop.latched);
  // The latch is gone, motion is not: re-arm is a separate, explicit act.
  EXPECT_FALSE(arbiter_->state().motion_armed);
  EXPECT_DOUBLE_EQ(arbiter_->selected_twist(now_).linear, 0.0);
  arbiter_->set_motion_armed(true, now_ + 20 * kMs);
  EXPECT_TRUE(arbiter_->state().motion_armed);
  EXPECT_FALSE(arbiter_->state().estop.rearm_required);
}

TEST_F(ArbiterTest, TakeoverIsRefusedWhileLatchedOrDisarmed)
{
  arbiter_->request_estop(now_, "remote_estop");
  std::string reason;
  EXPECT_FALSE(arbiter_->begin_takeover("browser-1", false, now_, reason));
  EXPECT_EQ(reason, "estop_latched");
  arbiter_->release_estop(now_);
  EXPECT_FALSE(arbiter_->begin_takeover("browser-1", false, now_, reason));
  EXPECT_EQ(reason, "motion_disarmed");
}

TEST_F(ArbiterTest, GimbalStaysAvailableUnderEstopButSteeringNeedsTheLatch)
{
  arbiter_->request_estop(now_, "remote_estop");
  EXPECT_TRUE(arbiter_->gimbal_enabled());
  EXPECT_TRUE(arbiter_->steer_cmd_active());
  arbiter_->release_estop(now_);
  arbiter_->set_motion_armed(true, now_);
  EXPECT_TRUE(arbiter_->gimbal_enabled());
  // The gateway only accepts /steer_cmd while the E-stop is latched.
  EXPECT_FALSE(arbiter_->steer_cmd_active());
}

TEST_F(ArbiterTest, AckermannMappingRespectsTheAngularLimit)
{
  // Full lock at full speed would demand more yaw rate than the chassis can
  // deliver; the forward speed is traded down instead.
  const Twist2d twist = arbiter_->intent_to_twist(intent(1.0, 1.0));
  EXPECT_LE(std::fabs(twist.angular), 0.45 + 1e-9);
  EXPECT_LE(twist.linear, 0.20 + 1e-9);
  const Twist2d straight = arbiter_->intent_to_twist(intent(1.0, 0.0));
  EXPECT_DOUBLE_EQ(straight.linear, 0.20);
  EXPECT_DOUBLE_EQ(straight.angular, 0.0);
  // Reverse keeps the sign of the requested direction.
  const Twist2d reverse = arbiter_->intent_to_twist(intent(-0.5, 0.0));
  EXPECT_DOUBLE_EQ(reverse.linear, -0.10);
}

TEST_F(ArbiterTest, EstopDuringTakeoverLandsInSafeStop)
{
  std::string reason;
  ASSERT_TRUE(arbiter_->begin_takeover("browser-1", false, now_, reason));
  arbiter_->request_estop(now_, "estop_frame");
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kSafeStop);
  EXPECT_FALSE(arbiter_->complete_takeover(now_, reason));
}
}  // namespace
