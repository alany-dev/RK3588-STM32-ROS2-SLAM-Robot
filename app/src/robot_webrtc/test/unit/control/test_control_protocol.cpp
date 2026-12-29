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
#include <string>

#include "robot_webrtc/common/metrics/latency_stats.hpp"
#include "robot_webrtc/control/protocol/control_protocol.hpp"
#include "robot_webrtc/control/protocol/motion_frame.hpp"

// Wire contract of .scratch/robot-webrtc/issues/13-control-protocol.md: the
// `control` JSON events and the fixed 36-byte `motion` frame.
namespace
{
using robot_webrtc::control::ControlEvent;
using robot_webrtc::control::ControlEventType;
using robot_webrtc::control::ControlParseResult;
using robot_webrtc::common::LatencyStats;
using robot_webrtc::control::Role;
using robot_webrtc::control::parse_control_event;
using robot_webrtc::control::role_allows;

ControlParseResult parse(const std::string & payload)
{
  return parse_control_event(payload.data(), payload.size());
}

TEST(ControlProtocolTest, TakeoverRequestIsParsedWithItsCertificate)
{
  const ControlParseResult result = parse(
    "{\"type\":\"takeover_request\",\"request_id\":\"r1\",\"session_id\":\"s1\"}");
  ASSERT_TRUE(result.ok) << result.detail;
  EXPECT_EQ(result.event.type, ControlEventType::kTakeover);
  EXPECT_EQ(result.event.request_id, "r1");
  EXPECT_EQ(result.event.session_id, "s1");
}

TEST(ControlProtocolTest, UnknownFieldsAreIgnoredNotRejected)
{
  const ControlParseResult result = parse(
    "{\"type\":\"status_request\",\"request_id\":\"r1\",\"session_id\":\"s1\","
    "\"future\":{\"nested\":[1,2,3]}}");
  ASSERT_TRUE(result.ok) << result.detail;
  EXPECT_EQ(result.event.type, ControlEventType::kStatus);
}

TEST(ControlProtocolTest, MalformedEventsCarryTheContractErrorCode)
{
  EXPECT_EQ(parse("not json").error_code, "invalid_message");
  EXPECT_EQ(
    parse("{\"type\":\"teleport_request\",\"request_id\":\"r\"}").error_code,
    "invalid_message");
  EXPECT_EQ(
    parse("{\"type\":\"release_request\",\"session_id\":\"s\"}").error_code,
    "invalid_message");
  EXPECT_EQ(
    parse(
      "{\"type\":\"recover_request\",\"request_id\":\"r\","
      "\"session_id\":\"s\",\"target\":\"sideways\"}").error_code, "invalid_message");
}

TEST(ControlProtocolTest, AuthAcceptsTheFlatAndTheNestedTokenForm)
{
  const ControlParseResult flat = parse(
    "{\"type\":\"auth\",\"request_id\":\"r\",\"session_id\":\"s\","
    "\"session_token\":\"abc.def.ghi\"}");
  ASSERT_TRUE(flat.ok) << flat.detail;
  EXPECT_EQ(flat.event.session_token, "abc.def.ghi");
  const ControlParseResult nested = parse(
    "{\"type\":\"auth\",\"request_id\":\"r\",\"session_id\":\"s\","
    "\"token\":{\"v\":1,\"p\":\"xyz\"}}");
  ASSERT_TRUE(nested.ok) << nested.detail;
  EXPECT_EQ(nested.event.session_token, "xyz");
  // A missing token is legal here; whether it authenticates is the session
  // manager's decision (dev fallback vs unauthorized).
  const ControlParseResult tokenless = parse(
    "{\"type\":\"auth\",\"request_id\":\"r\",\"session_id\":\"s\"}");
  ASSERT_TRUE(tokenless.ok) << tokenless.detail;
  EXPECT_TRUE(tokenless.event.session_token.empty());
  EXPECT_EQ(
    parse(
      "{\"type\":\"auth\",\"request_id\":\"r\",\"session_id\":\"s\","
      "\"token\":{\"v\":1,\"p\":42}}").error_code, "invalid_message");
  // session_id is mandatory on every event; request_id only where a reply pairs.
  EXPECT_EQ(parse("{\"type\":\"auth\",\"request_id\":\"r\"}").error_code, "invalid_message");
  EXPECT_TRUE(parse("{\"type\":\"auth\",\"session_id\":\"s\",\"session_token\":\"a.b.c\"}").ok);
}

TEST(ControlProtocolTest, RolesGateEveryControlIntent)
{
  // A viewer may look and nothing else (criterion ①).
  EXPECT_TRUE(role_allows(Role::kViewer, ControlEventType::kStatus));
  EXPECT_FALSE(role_allows(Role::kViewer, ControlEventType::kTakeover));
  EXPECT_FALSE(role_allows(Role::kViewer, ControlEventType::kEstop));
  for (const auto type : {ControlEventType::kTakeover, ControlEventType::kRelease,
      ControlEventType::kRecover, ControlEventType::kEstop, ControlEventType::kRearm})
  {
    EXPECT_TRUE(role_allows(Role::kOperator, type));
    EXPECT_TRUE(role_allows(Role::kAdmin, type));
  }
  // Force release belongs to the admin alone.
  EXPECT_FALSE(role_allows(Role::kOperator, ControlEventType::kForceRelease));
  EXPECT_TRUE(role_allows(Role::kAdmin, ControlEventType::kForceRelease));
}

TEST(ControlProtocolTest, RejectionRepliesArePairedByRequestId)
{
  ControlEvent event;
  event.type = ControlEventType::kTakeover;
  event.request_id = "req-7";
  const auto reply = robot_webrtc::control::make_error_reply(event, "busy", "takeover in progress");
  EXPECT_EQ(reply.type, "takeover_result");
  EXPECT_EQ(reply.request_id, "req-7");
  const std::string json = reply.to_json();
  EXPECT_NE(json.find("\"accepted\":false"), std::string::npos) << json;
  EXPECT_NE(json.find("\"reason\":\"busy\""), std::string::npos) << json;
}

TEST(ControlProtocolTest, MediaActionRequestIsValidatedAndRoleGated)
{
  const ControlParseResult parsed = parse(
    "{\"type\":\"media_action_request\",\"request_id\":\"m1\","
    "\"session_id\":\"s1\",\"action\":\"retry\",\"target\":\"mpp\"}");
  ASSERT_TRUE(parsed.ok) << parsed.detail;
  EXPECT_EQ(parsed.event.type, ControlEventType::kMediaAction);
  EXPECT_EQ(parsed.event.media_action, "retry");
  EXPECT_EQ(parsed.event.media_target, "mpp");
  const ControlParseResult default_target = parse(
    "{\"type\":\"media_action_request\",\"request_id\":\"m2\","
    "\"session_id\":\"s1\",\"action\":\"auto\"}");
  ASSERT_TRUE(default_target.ok) << default_target.detail;
  EXPECT_EQ(default_target.event.media_target, "all");
  EXPECT_EQ(
    parse(
      "{\"type\":\"media_action_request\",\"request_id\":\"m3\","
      "\"session_id\":\"s1\"}").error_code, "invalid_message");
  EXPECT_EQ(
    parse(
      "{\"type\":\"media_action_request\",\"request_id\":\"m4\","
      "\"session_id\":\"s1\",\"action\":\"stop\"}").error_code,
    "invalid_message");
  EXPECT_EQ(
    parse(
      "{\"type\":\"media_action_request\",\"request_id\":\"m5\","
      "\"session_id\":\"s1\",\"action\":\"hold\",\"target\":\"can0\"}")
    .error_code, "invalid_message");
  EXPECT_FALSE(role_allows(Role::kViewer, ControlEventType::kMediaAction));
  EXPECT_TRUE(role_allows(Role::kOperator, ControlEventType::kMediaAction));
  EXPECT_TRUE(role_allows(Role::kAdmin, ControlEventType::kMediaAction));
}

TEST(ControlProtocolTest, LatencyPercentileUsesTheRecentWindow)
{
  LatencyStats stats(4);
  for (int i = 1; i <= 4; ++i) {
    stats.add(static_cast<double>(i));
  }
  EXPECT_DOUBLE_EQ(stats.percentile(0.95), 4.0);
  stats.add(50.0);
  // The oldest sample drops out of the four-wide window.
  EXPECT_EQ(stats.count(), 4u);
  EXPECT_DOUBLE_EQ(stats.percentile(0.0), 2.0);
}

}  // namespace
