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
#include <string>
#include <vector>

#include "robot_webrtc/control/arbiter/control_arbiter.hpp"
#include "robot_webrtc/control/session/control_session.hpp"
#include "robot_webrtc/common/json/json_object.hpp"
#include "robot_webrtc/control/protocol/motion_frame.hpp"
#include "robot_webrtc/common/auth/session_token.hpp"

// The Web-facing half of ticket 13: who may drive, who may stop, and what a
// session is told when it asks.  Everything here runs on the node's single
// thread, so the tests drive it exactly like the real DataChannel drain loop.
namespace
{
using robot_webrtc::control::ArbiterParams;
using robot_webrtc::control::AuthorityMode;
using robot_webrtc::control::ControlArbiter;
using robot_webrtc::control::ControllerSessionConfig;
using robot_webrtc::control::ControlSessionManager;
using robot_webrtc::control::OdomState;
using robot_webrtc::control::Role;
using robot_webrtc::common::SessionClaims;
using robot_webrtc::control::SessionId;
using robot_webrtc::control::RawMotionFrame;
using robot_webrtc::common::base64url_encode;
using robot_webrtc::common::hmac_sha256;

constexpr int64_t kMs = 1'000'000;
constexpr const char * kJwtSecret = "unit-test-secret";
constexpr int64_t kNowUnix = 1'767'000'000;

std::string make_jwt(const std::string & sid, const std::string & role, int64_t exp = 0)
{
  const std::string header = base64url_encode(
    reinterpret_cast<const uint8_t *>("{\"alg\":\"HS256\",\"typ\":\"JWT\"}"), 27);
  const std::string payload_text =
    "{\"sub\":\"" + sid + "\",\"sid\":\"" + sid +
    "\",\"robot_id\":\"robot\",\"role\":\"" + role +
    "\",\"ver\":1,\"exp\":" + std::to_string(exp == 0 ? kNowUnix + 600 : exp) + "}";
  const std::string payload = base64url_encode(
    reinterpret_cast<const uint8_t *>(payload_text.data()), payload_text.size());
  const std::string signing_input = header + "." + payload;
  const auto mac = hmac_sha256(
    reinterpret_cast<const uint8_t *>(kJwtSecret), std::string(kJwtSecret).size(),
    reinterpret_cast<const uint8_t *>(signing_input.data()), signing_input.size());
  return signing_input + "." + base64url_encode(mac.data(), mac.size());
}

class SessionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    params_.nav_cancel_timeout_ns = 3000 * kMs;
    arbiter_.reset(new ControlArbiter(params_));
    arbiter_->set_motion_armed(true, 0);
    ControllerSessionConfig config;
    config.jwt_secret = kJwtSecret;
    config.robot_id = "robot";
    sessions_.reset(
      new ControlSessionManager(
        *arbiter_, config, [this]() {
          return wall_ns_;
        }));
  }

  void connect(const SessionId & id)
  {
    sessions_->register_session(
      id, [this](const SessionId & to, const std::string & json) {
        outbox[to].push_back(json);
      });
  }

  void authenticate(const SessionId & id, const std::string & role)
  {
    connect(id);
    sessions_->handle_control_message(
      id,
      "{\"type\":\"auth\",\"request_id\":\"a\",\"session_id\":\"" + id +
      "\",\"session_token\":\"" + make_jwt(id, role) + "\"}");
  }

  void control(const SessionId & id, const std::string & payload)
  {
    sessions_->handle_control_message(id, payload);
  }

  // Replies and state broadcasts share the outbox; a test that asserts on an
  // answer has to ask for the answer rather than for back().
  static constexpr const char * kStateType = "\"type\":\"state\"";

  std::string last_reply(const SessionId & id) const
  {
    const auto it = outbox.find(id);
    if (it == outbox.end()) {
      return std::string();
    }
    for (auto entry = it->second.rbegin(); entry != it->second.rend(); ++entry) {
      if (entry->find(kStateType) == std::string::npos) {
        return *entry;
      }
    }
    return std::string();
  }

  // Minimal projection of a reply/state JSON, enough for assertions.
  std::map<std::string, std::string> fields(const std::string & json) const
  {
    std::map<std::string, std::string> out;
    // Numbers keep their literal form: JsonValue::text already holds it, and a
    // double would print 250 as "250.000000".
    robot_webrtc::common::JsonObject object;
    std::string error;
    if (!object.parse(json.data(), json.size(), error)) {
      return out;
    }
    for (const char * key : {"type", "accepted", "reason", "authority_mode", "estop_latched",
        "motion_armed", "control_token", "lease_ms", "detail"})
    {
      robot_webrtc::common::JsonValue value;
      if (object.get(key, value)) {
        out[key] = value.is_bool() ? std::string(value.boolean ? "true" : "false") : value.text;
      }
    }
    return out;
  }

  void stop_robot()
  {
    OdomState odom;
    odom.linear = 0.0;
    odom.angular = 0.0;
    arbiter_->odom(odom, now_ns_);
  }

  // Runs a takeover to completion (Nav2 already idle, robot standing still).
  void take_control(const SessionId & id)
  {
    control(
      id,
      "{\"type\":\"takeover_request\",\"request_id\":\"t\",\"session_id\":\"" +
      id + "\"}");
    stop_robot();
    sessions_->tick(now_ns_);
  }

  // Builds a valid, armed 20 Hz frame for the given control token.
  std::vector<uint8_t> motion(uint32_t token, uint32_t seq, double linear)
  {
    robot_webrtc::control::RawMotionFrame frame;
    frame.version = robot_webrtc::control::kMotionProtocolVersion;
    frame.type = robot_webrtc::control::kMotionFrameType;
    frame.flags = static_cast<uint16_t>(robot_webrtc::control::kMotionFlagDeadman |
      robot_webrtc::control::kMotionFlagEnable);
    frame.seq = seq;
    frame.control_token = token;
    frame.linear = static_cast<float>(linear);
    std::vector<uint8_t> out(robot_webrtc::control::kMotionFrameSize, 0);
    robot_webrtc::control::write_motion_frame(frame, out.data());
    return out;
  }

  ArbiterParams params_;
  std::unique_ptr<ControlArbiter> arbiter_;
  std::unique_ptr<ControlSessionManager> sessions_;
  std::map<SessionId, std::vector<std::string>> outbox;
  int64_t now_ns_ = 1000 * kMs;
  int64_t wall_ns_ = kNowUnix * 1'000'000'000 + 1000 * kMs;
};

TEST_F(SessionTest, OperatorTakesOverAndReceivesAToken)
{
  authenticate("s1", "operator");
  EXPECT_EQ(sessions_->role_of("s1"), Role::kOperator);
  take_control("s1");
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kRemote);
  EXPECT_EQ(arbiter_->state().active_controller_id, "s1");
  EXPECT_EQ(fields(last_reply("s1"))["type"], "takeover_result");
  EXPECT_EQ(fields(last_reply("s1"))["accepted"], "true");
  EXPECT_NE(fields(last_reply("s1"))["control_token"], "0");
  EXPECT_EQ(fields(last_reply("s1"))["lease_ms"], "250");
}

TEST_F(SessionTest, ViewerIsRejectedAndCannotMove)
{
  authenticate("v1", "viewer");
  control("v1", "{\"type\":\"takeover_request\",\"request_id\":\"t\",\"session_id\":\"v1\"}");
  EXPECT_EQ(fields(last_reply("v1"))["reason"], "forbidden");
  EXPECT_NE(arbiter_->state().mode, AuthorityMode::kRemote);
  // Even a crafted motion frame is dropped before it reaches the arbiter.
  EXPECT_FALSE(
    sessions_->handle_motion_frame(
      "v1", motion(1, 1, 1.0).data(),
      robot_webrtc::control::kMotionFrameSize, now_ns_));
  EXPECT_DOUBLE_EQ(arbiter_->selected_twist(now_ns_).linear, 0.0);
}

TEST_F(SessionTest, UnauthenticatedSessionIsRefused)
{
  connect("x1");
  control("x1", "{\"type\":\"takeover_request\",\"request_id\":\"t\",\"session_id\":\"x1\"}");
  EXPECT_EQ(fields(last_reply("x1"))["reason"], "unauthorized");
}

TEST_F(SessionTest, ForgedOrExpiredTokenIsRefused)
{
  connect("f1");
  stop_robot();
  control(
    "f1", "{\"type\":\"auth\",\"request_id\":\"a\",\"session_id\":\"f1\","
    "\"session_token\":\"a.b.c\"}");
  EXPECT_EQ(fields(last_reply("f1"))["reason"], "unauthorized");
  const std::string expired = make_jwt("f2", "operator", kNowUnix - 60);
  connect("f2");
  control(
    "f2",
    "{\"type\":\"auth\",\"request_id\":\"a\",\"session_id\":\"f2\","
    "\"session_token\":\"" + expired + "\"}");
  EXPECT_EQ(fields(last_reply("f2"))["reason"], "unauthorized");
  EXPECT_EQ(sessions_->role_of("f2"), Role::kNone);
}

TEST_F(SessionTest, TokenBoundToAnotherSessionIsRefused)
{
  connect("s9");
  // The JWT was minted for s1 but presented on s9's channel.
  control(
    "s9",
    "{\"type\":\"auth\",\"request_id\":\"a\",\"session_id\":\"s9\","
    "\"session_token\":\"" + make_jwt("s1", "operator") + "\"}");
  EXPECT_EQ(fields(last_reply("s9"))["reason"], "unauthorized");
}

TEST_F(SessionTest, AdminForceReleaseStopsTheActiveOperator)
{
  authenticate("op", "operator");
  take_control("op");
  // The browser only learns the token from takeover_result; read it from there.
  const uint32_t token =
    static_cast<uint32_t>(std::stoul(fields(last_reply("op"))["control_token"]));
  EXPECT_NE(token, 0u);
  EXPECT_TRUE(
    sessions_->handle_motion_frame(
      "op", motion(token, 1, 0.5).data(),
      robot_webrtc::control::kMotionFrameSize, now_ns_));
  EXPECT_GT(arbiter_->selected_twist(now_ns_).linear, 0.0);

  authenticate("ad", "admin");
  control("ad", "{\"type\":\"force_release_request\",\"request_id\":\"f\",\"session_id\":\"ad\"}");
  EXPECT_EQ(fields(last_reply("ad"))["accepted"], "true");
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kSafeStop);
  EXPECT_DOUBLE_EQ(arbiter_->selected_twist(now_ns_).linear, 0.0);
  // The pulled-back token no longer moves anything.
  EXPECT_FALSE(
    sessions_->handle_motion_frame(
      "op", motion(token, 2, 0.5).data(),
      robot_webrtc::control::kMotionFrameSize, now_ns_));
}

TEST_F(SessionTest, OperatorCannotForceRelease)
{
  authenticate("op", "operator");
  take_control("op");
  authenticate("op2", "operator");
  control(
    "op2",
    "{\"type\":\"force_release_request\",\"request_id\":\"f\",\"session_id\":\"op2\"}");
  EXPECT_EQ(fields(last_reply("op2"))["reason"], "forbidden");
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kRemote);
}

TEST_F(SessionTest, EstopAndRearmFlow)
{
  authenticate("op", "operator");
  take_control("op");
  control("op", "{\"type\":\"estop_request\",\"request_id\":\"e\",\"session_id\":\"op\"}");
  EXPECT_EQ(fields(last_reply("op"))["accepted"], "true");
  EXPECT_TRUE(arbiter_->state().estop.latched);
  EXPECT_TRUE(arbiter_->state().estop.rearm_required);
  // Re-arm is refused until the latch is physically released.
  control("op", "{\"type\":\"rearm_request\",\"request_id\":\"r\",\"session_id\":\"op\"}");
  EXPECT_EQ(fields(last_reply("op"))["reason"], "invalid_state");
  arbiter_->release_estop(now_ns_);
  control("op", "{\"type\":\"rearm_request\",\"request_id\":\"r2\",\"session_id\":\"op\"}");
  EXPECT_EQ(fields(last_reply("op"))["accepted"], "true");
  EXPECT_TRUE(arbiter_->state().motion_armed);
}

TEST_F(SessionTest, EstopFrameStopsEvenWithoutAuthority)
{
  authenticate("v2", "operator");
  std::vector<uint8_t> frame = motion(0, 1, 0.0);
  // flags are the LE u16 at offset 2; bit 2 requests the E-stop.
  frame[2] = static_cast<uint8_t>(frame[2] | 0x04);
  EXPECT_TRUE(
    sessions_->handle_motion_frame(
      "v2", frame.data(),
      robot_webrtc::control::kMotionFrameSize, now_ns_));
  EXPECT_TRUE(arbiter_->state().estop.latched);
}

TEST_F(SessionTest, ConnectionLossDuringRemoteIsSafeStop)
{
  authenticate("op", "operator");
  take_control("op");
  sessions_->on_connection_closed("op", now_ns_);
  EXPECT_EQ(arbiter_->state().mode, AuthorityMode::kSafeStop);
  EXPECT_EQ(arbiter_->state().last_transition_reason, "connection_closed");
}

TEST_F(SessionTest, UnverifiedDevModeCannotExceedOperator)
{
  ControllerSessionConfig config;
  config.allow_unverified_sessions = true;
  // No jwt_secret: the dev fallback is the whole point of this test.
  config.jwt_secret.clear();
  ControlArbiter local(params_);
  local.set_motion_armed(true, 0);
  ControlSessionManager dev(local, config, [this]() {return wall_ns_;});
  std::vector<std::string> dev_outbox;
  dev.register_session(
    "d1", [&dev_outbox](const SessionId &, const std::string & json) {
      dev_outbox.push_back(json);
    });
  dev.handle_control_message(
    "d1",
    "{\"type\":\"auth\",\"request_id\":\"a\",\"session_id\":\"d1\"}");
  EXPECT_EQ(dev.role_of("d1"), Role::kOperator);
  dev.handle_control_message(
    "d1",
    "{\"type\":\"force_release_request\",\"request_id\":\"f\",\"session_id\":\"d1\"}");
  // Dev mode never grants admin: the force-release comes back forbidden.
  std::string last;
  for (const std::string & entry : dev_outbox) {
    if (entry.find("force_release_result") != std::string::npos) {
      last = entry;
    }
  }
  EXPECT_NE(last.find("forbidden"), std::string::npos) << last;
  EXPECT_NE(local.state().mode, AuthorityMode::kSafeStop);
}

TEST_F(SessionTest, MediaActionIsForwardedForOperatorAndRejectedForViewer)
{
  ControllerSessionConfig config;
  config.jwt_secret = kJwtSecret;
  config.robot_id = "robot";
  std::string seen_action;
  std::string seen_target;
  bool handler_ok = true;
  config.media_action_handler =
    [&](const std::string & action, const std::string & target, std::string & error) {
      seen_action = action;
      seen_target = target;
      if (!handler_ok) {
        error = "stage not degraded";
        return false;
      }
      return true;
    };
  ControlArbiter local(params_);
  local.set_motion_armed(true, 0);
  ControlSessionManager manager(local, config, [this]() {return wall_ns_;});
  std::vector<std::string> outbox;
  manager.register_session(
    "dev", [&outbox](const SessionId &, const std::string & json) {
      outbox.push_back(json);
    });
  manager.handle_control_message(
    "dev",
    "{\"type\":\"auth\",\"request_id\":\"a\",\"session_id\":\"dev\","
    "\"session_token\":\"" + make_jwt("dev", "operator") + "\"}");
  manager.handle_control_message(
    "dev",
    "{\"type\":\"media_action_request\",\"request_id\":\"m1\","
    "\"session_id\":\"dev\",\"action\":\"hold\",\"target\":\"mpp\"}");
  EXPECT_EQ(seen_action, "hold");
  EXPECT_EQ(seen_target, "mpp");
  std::string last;
  for (const std::string & entry : outbox) {
    if (entry.find("media_action_result") != std::string::npos) {
      last = entry;
    }
  }
  EXPECT_NE(last.find("\"accepted\":true"), std::string::npos) << last;
  handler_ok = false;
  manager.handle_control_message(
    "dev",
    "{\"type\":\"media_action_request\",\"request_id\":\"m2\","
    "\"session_id\":\"dev\",\"action\":\"hold\",\"target\":\"mpp\"}");
  last.clear();
  for (const std::string & entry : outbox) {
    if (entry.find("media_action_result") != std::string::npos) {
      last = entry;
    }
  }
  EXPECT_NE(last.find("\"accepted\":false"), std::string::npos) << last;
  EXPECT_NE(last.find("stage not degraded"), std::string::npos) << last;

  manager.register_session(
    "view", [&outbox](const SessionId &, const std::string & json) {
      outbox.push_back(json);
    });
  manager.handle_control_message(
    "view",
    "{\"type\":\"auth\",\"request_id\":\"a2\",\"session_id\":\"view\","
    "\"session_token\":\"" + make_jwt("view", "viewer") + "\"}");
  seen_action.clear();
  manager.handle_control_message(
    "view",
    "{\"type\":\"media_action_request\",\"request_id\":\"m3\","
    "\"session_id\":\"view\",\"action\":\"hold\",\"target\":\"mpp\"}");
  EXPECT_TRUE(seen_action.empty());
  last.clear();
  for (const std::string & entry : outbox) {
    if (entry.find("media_action_result") != std::string::npos &&
      entry.find("m3") != std::string::npos)
    {
      last = entry;
    }
  }
  EXPECT_NE(last.find("forbidden"), std::string::npos) << last;
}

}  // namespace
