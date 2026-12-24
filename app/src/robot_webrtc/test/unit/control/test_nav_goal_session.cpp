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

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/common/auth/session_token.hpp"
#include "robot_webrtc/common/json/json_object.hpp"
#include "robot_webrtc/control/arbiter/control_arbiter.hpp"
#include "robot_webrtc/control/protocol/control_protocol.hpp"
#include "robot_webrtc/control/session/control_session.hpp"

// The Web-facing half of ticket 15: who may send target/cruise goals, what is
// refused before the node ever sees it, and how an accepted dispatch is paired
// with its result.  Everything runs on the node's single thread, exactly like
// the real DataChannel drain loop.
namespace
{
using robot_webrtc::common::base64url_encode;
using robot_webrtc::common::hmac_sha256;
using robot_webrtc::common::JsonObject;
using robot_webrtc::common::JsonValue;
using robot_webrtc::control::ArbiterParams;
using robot_webrtc::control::AuthorityMode;
using robot_webrtc::control::ControlArbiter;
using robot_webrtc::control::ControllerSessionConfig;
using robot_webrtc::control::ControlSessionManager;
using robot_webrtc::control::NavCancelOutcome;
using robot_webrtc::control::NavGoalOutcome;
using robot_webrtc::control::NavGoalRequestInfo;
using robot_webrtc::control::OdomState;
using robot_webrtc::control::Role;
using robot_webrtc::control::SessionId;

constexpr int64_t kMs = 1'000'000;
constexpr const char * kJwtSecret = "unit-test-secret";
constexpr int64_t kNowUnix = 1'767'000'000;

std::string make_jwt(const std::string & sid, const std::string & role)
{
  const std::string header = base64url_encode(
    reinterpret_cast<const uint8_t *>("{\"alg\":\"HS256\",\"typ\":\"JWT\"}"), 27);
  const std::string payload_text =
    "{\"sub\":\"" + sid + "\",\"sid\":\"" + sid +
    "\",\"robot_id\":\"robot\",\"role\":\"" + role +
    "\",\"ver\":1,\"exp\":" + std::to_string(kNowUnix + 600) + "}";
  const std::string payload = base64url_encode(
    reinterpret_cast<const uint8_t *>(payload_text.data()), payload_text.size());
  const std::string signing_input = header + "." + payload;
  const auto mac = hmac_sha256(
    reinterpret_cast<const uint8_t *>(kJwtSecret), std::string(kJwtSecret).size(),
    reinterpret_cast<const uint8_t *>(signing_input.data()), signing_input.size());
  return signing_input + "." + base64url_encode(mac.data(), mac.size());
}

class NavGoalSessionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    params_.nav_cancel_timeout_ns = 3000 * kMs;
    arbiter_.reset(new ControlArbiter(params_));
    arbiter_->set_motion_armed(true, 0);
    config_.jwt_secret = kJwtSecret;
    config_.robot_id = "robot";
    config_.nav_goal_busy = [this]() {
        return busy;
      };
    config_.start_nav_goal =
      [this](const NavGoalRequestInfo & request, uint64_t) {
        dispatched.push_back(request);
        NavGoalOutcome outcome;
        outcome.accepted = true;
        outcome.waypoint_count = static_cast<int>(request.poses.size());
        outcome.detail = "dispatched";
        return outcome;
      };
    config_.cancel_nav_goal = [this]() {
        NavCancelOutcome outcome;
        outcome.accepted = busy;
        outcome.reason = busy ? "" : "invalid_state";
        outcome.detail = busy ? "canceling" : "no active Nav2 goal";
        outcome.nav_state = "idle";
        return outcome;
      };
    sessions_.reset(
      new ControlSessionManager(
        *arbiter_, config_, [this]() {
          return wall_ns_;
        }));
  }

  void authenticate(const SessionId & id, const std::string & role)
  {
    sessions_->register_session(
      id, [this](const SessionId & to, const std::string & json) {
        outbox[to].push_back(json);
      });
    sessions_->handle_control_message(
      id,
      "{\"type\":\"auth\",\"request_id\":\"a\",\"session_id\":\"" + id +
      "\",\"session_token\":\"" + make_jwt(id, role) + "\"}");
  }

  std::string goal_json(const SessionId & id, const std::string & request_id, size_t count)
  {
    std::string payload =
      "{\"type\":\"nav_goal_request\",\"request_id\":\"" + request_id +
      "\",\"session_id\":\"" + id + "\",\"frame_id\":\"map\",\"poses\":[";
    for (size_t i = 0; i < count; ++i) {
      if (i > 0) {
        payload += ",";
      }
      payload += "{\"x\":1.0,\"y\":2.0,\"yaw\":0.0}";
    }
    payload += "]}";
    return payload;
  }

  std::string cancel_json(const SessionId & id, const std::string & request_id)
  {
    return "{\"type\":\"nav_cancel_request\",\"request_id\":\"" + request_id +
           "\",\"session_id\":\"" + id + "\"}";
  }

  // A refusal is always paired, so the test never asserts on an absent reply.
  std::string last_of(const SessionId & id, const std::string & type) const
  {
    const auto found = messages_of(id, type);
    return found.empty() ? std::string() : found.back();
  }

  std::vector<std::string> messages_of(const SessionId & id, const std::string & type) const
  {
    std::vector<std::string> out;
    const auto it = outbox.find(id);
    if (it == outbox.end()) {
      return out;
    }
    const std::string needle = "\"type\":\"" + type + "\"";
    for (const std::string & entry : it->second) {
      if (entry.find(needle) != std::string::npos) {
        out.push_back(entry);
      }
    }
    return out;
  }

  std::map<std::string, std::string> fields(const std::string & json) const
  {
    std::map<std::string, std::string> out;
    JsonObject object;
    std::string error;
    if (!object.parse(json.data(), json.size(), error)) {
      return out;
    }
    for (const char * key : {"type", "request_id", "accepted", "reason", "nav_state",
        "active_goal_id", "waypoint_count", "detail"})
    {
      JsonValue value;
      if (object.get(key, value)) {
        out[key] = value.is_bool() ? std::string(value.boolean ? "true" : "false") : value.text;
      }
    }
    return out;
  }

  // Puts the arbiter in REMOTE, the state a Web goal must be refused in.
  void take_control(const SessionId & id)
  {
    sessions_->handle_control_message(
      id,
      "{\"type\":\"takeover_request\",\"request_id\":\"t\",\"session_id\":\"" +
      id + "\"}");
    OdomState odom;
    arbiter_->odom(odom, now_ns_);
    sessions_->tick(now_ns_);
  }

  ArbiterParams params_;
  ControllerSessionConfig config_;
  std::unique_ptr<ControlArbiter> arbiter_;
  std::unique_ptr<ControlSessionManager> sessions_;
  std::map<SessionId, std::vector<std::string>> outbox;
  std::vector<NavGoalRequestInfo> dispatched;
  bool busy = false;
  int64_t now_ns_ = 1000 * kMs;
  int64_t wall_ns_ = kNowUnix * 1'000'000'000 + 1000 * kMs;
};

TEST_F(NavGoalSessionTest, OperatorGetsAPairedResultOnlyWhenNav2Answers)
{
  authenticate("op", "operator");
  sessions_->handle_control_message("op", goal_json("op", "n1", 1));
  ASSERT_EQ(dispatched.size(), 1u);
  EXPECT_EQ(dispatched[0].request_id, "n1");
  ASSERT_EQ(dispatched[0].poses.size(), 1u);
  // The request was accepted for dispatch, but the browser must not yet see a
  // result: Nav2 has not answered the action goal.
  EXPECT_TRUE(messages_of("op", "nav_goal_result").empty());

  NavGoalOutcome outcome;
  outcome.accepted = true;
  outcome.nav_state = "accepted";
  outcome.active_goal_id = "goal-42";
  EXPECT_TRUE(sessions_->complete_nav_goal(1, outcome));
  const auto results = messages_of("op", "nav_goal_result");
  ASSERT_EQ(results.size(), 1u);
  const auto reply = fields(results.back());
  EXPECT_EQ(reply.at("request_id"), "n1");
  EXPECT_EQ(reply.at("accepted"), "true");
  EXPECT_EQ(reply.at("active_goal_id"), "goal-42");
  EXPECT_EQ(reply.at("waypoint_count"), "1");
  // The pairing is used once: a duplicate completion has nowhere to go.
  EXPECT_FALSE(sessions_->complete_nav_goal(1, outcome));
}

TEST_F(NavGoalSessionTest, CruiseRouteCarriesEveryWaypointAndTheWaypointCount)
{
  authenticate("op", "operator");
  sessions_->handle_control_message("op", goal_json("op", "n2", 3));
  ASSERT_EQ(dispatched.size(), 1u);
  ASSERT_EQ(dispatched[0].poses.size(), 3u);
  NavGoalOutcome outcome;
  outcome.accepted = false;
  outcome.reason = "timeout";
  ASSERT_TRUE(sessions_->complete_nav_goal(1, outcome));
  const auto reply = fields(messages_of("op", "nav_goal_result").back());
  EXPECT_EQ(reply.at("accepted"), "false");
  EXPECT_EQ(reply.at("reason"), "timeout");
  EXPECT_EQ(reply.at("waypoint_count"), "3");
}

TEST_F(NavGoalSessionTest, ViewerIsForbiddenAndNothingIsDispatched)
{
  authenticate("viewer", "viewer");
  sessions_->handle_control_message("viewer", goal_json("viewer", "n1", 1));
  EXPECT_TRUE(dispatched.empty());
  const auto reply = fields(messages_of("viewer", "nav_goal_result").back());
  EXPECT_EQ(reply.at("accepted"), "false");
  EXPECT_EQ(reply.at("reason"), "forbidden");
}

TEST_F(NavGoalSessionTest, NonAutoAuthorityIsInvalidState)
{
  authenticate("op", "operator");
  take_control("op");
  ASSERT_EQ(arbiter_->state().mode, AuthorityMode::kRemote);
  sessions_->handle_control_message("op", goal_json("op", "n1", 1));
  EXPECT_TRUE(dispatched.empty());
  const auto reply = fields(messages_of("op", "nav_goal_result").back());
  EXPECT_EQ(reply.at("reason"), "invalid_state");
  EXPECT_NE(reply.at("detail").find("REMOTE"), std::string::npos);
}

TEST_F(NavGoalSessionTest, EstopAndDisarmedAreRefusedBeforeDispatch)
{
  authenticate("op", "operator");
  arbiter_->request_estop(now_ns_, "remote_estop");
  sessions_->handle_control_message("op", goal_json("op", "n1", 1));
  EXPECT_TRUE(dispatched.empty());
  EXPECT_EQ(
    fields(messages_of("op", "nav_goal_result").back()).at("reason"), "estop_latched");
  // Release the latch without re-arming: still refused, because motion is not
  // armed.
  arbiter_->release_estop(now_ns_);
  sessions_->handle_control_message("op", goal_json("op", "n2", 1));
  EXPECT_TRUE(dispatched.empty());
  EXPECT_EQ(
    fields(messages_of("op", "nav_goal_result").back()).at("reason"),
    "motion_disarmed");
  arbiter_->set_motion_armed(true, now_ns_);
  sessions_->handle_control_message("op", goal_json("op", "n3", 1));
  EXPECT_EQ(dispatched.size(), 1u);
}

TEST_F(NavGoalSessionTest, AnActiveGoalMakesTheGateBusy)
{
  authenticate("op", "operator");
  busy = true;
  sessions_->handle_control_message("op", goal_json("op", "n1", 2));
  EXPECT_TRUE(dispatched.empty());
  const auto reply = fields(messages_of("op", "nav_goal_result").back());
  EXPECT_EQ(reply.at("reason"), "busy");
  EXPECT_EQ(reply.at("waypoint_count"), "2");
}

TEST_F(NavGoalSessionTest, CancelIsPairedAndRefusedWhenNothingIsActive)
{
  authenticate("op", "operator");
  sessions_->handle_control_message("op", cancel_json("op", "c1"));
  const auto refused = fields(messages_of("op", "nav_cancel_result").back());
  EXPECT_EQ(refused.at("request_id"), "c1");
  EXPECT_EQ(refused.at("accepted"), "false");
  EXPECT_EQ(refused.at("reason"), "invalid_state");
  busy = true;
  sessions_->handle_control_message("op", cancel_json("op", "c2"));
  const auto accepted = fields(messages_of("op", "nav_cancel_result").back());
  EXPECT_EQ(accepted.at("request_id"), "c2");
  EXPECT_EQ(accepted.at("accepted"), "true");
  EXPECT_EQ(accepted.at("nav_state"), "idle");
}

TEST_F(NavGoalSessionTest, ClosingTheSessionDropsItsDeferredPairing)
{
  authenticate("op", "operator");
  sessions_->handle_control_message("op", goal_json("op", "n1", 1));
  ASSERT_EQ(dispatched.size(), 1u);
  sessions_->on_connection_closed("op", now_ns_);
  NavGoalOutcome outcome;
  outcome.accepted = true;
  EXPECT_FALSE(sessions_->complete_nav_goal(1, outcome));
}

TEST_F(NavGoalSessionTest, MalformedRequestsGetThePairedRefusal)
{
  authenticate("op", "operator");
  sessions_->handle_control_message(
    "op",
    std::string("{\"type\":\"nav_goal_request\",\"request_id\":\"bad\",") +
    "\"session_id\":\"op\",\"frame_id\":\"odom\",\"poses\":[{\"x\":0,\"y\":0}]}");
  const auto reply = fields(messages_of("op", "nav_goal_result").back());
  EXPECT_EQ(reply.at("request_id"), "bad");
  EXPECT_EQ(reply.at("accepted"), "false");
  EXPECT_EQ(reply.at("reason"), "invalid_message");
}
}  // namespace
