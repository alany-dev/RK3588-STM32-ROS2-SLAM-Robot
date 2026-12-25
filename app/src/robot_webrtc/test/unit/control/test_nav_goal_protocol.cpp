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

#include "robot_webrtc/control/protocol/control_protocol.hpp"

// Wire contract for Web target/cruise goals: `.scratch/robot-webrtc/issues/
// 13-control-protocol.md` §需求变更 and ticket 15 criterion ①.  The parser is
// the only gate before the arbiter; a pose that reaches Nav2 has passed here.
namespace
{
using robot_webrtc::control::ControlEvent;
using robot_webrtc::control::ControlEventType;
using robot_webrtc::control::ControlParseResult;
using robot_webrtc::control::NavPose;
using robot_webrtc::control::Role;
using robot_webrtc::control::kNavGoalRequestMaxBytes;
using robot_webrtc::control::kNavMaxWaypoints;
using robot_webrtc::control::make_error_reply;
using robot_webrtc::control::parse_control_event;
using robot_webrtc::control::role_allows;

ControlParseResult parse(const std::string & payload)
{
  return parse_control_event(payload.data(), payload.size());
}

std::string poses(size_t count)
{
  std::string out = "[";
  for (size_t i = 0; i < count; ++i) {
    if (i > 0) {
      out += ",";
    }
    out += "{\"x\":1.5,\"y\":-2.25,\"yaw\":0.5}";
  }
  out += "]";
  return out;
}

std::string goal_request(const std::string & poses_json, const std::string & frame = "map")
{
  return "{\"type\":\"nav_goal_request\",\"request_id\":\"n1\",\"session_id\":\"s1\","
         "\"frame_id\":\"" + frame + "\",\"poses\":" + poses_json + "}";
}
}  // namespace

TEST(NavGoalProtocolTest, SinglePoseAndCruiseRouteParse)
{
  const ControlParseResult single = parse(goal_request(poses(1)));
  ASSERT_TRUE(single.ok) << single.detail;
  EXPECT_EQ(single.event.type, ControlEventType::kNavGoal);
  EXPECT_EQ(single.event.request_id, "n1");
  EXPECT_EQ(single.event.frame_id, "map");
  ASSERT_EQ(single.event.poses.size(), 1u);
  EXPECT_DOUBLE_EQ(single.event.poses[0].x, 1.5);
  EXPECT_DOUBLE_EQ(single.event.poses[0].y, -2.25);
  EXPECT_DOUBLE_EQ(single.event.poses[0].yaw, 0.5);

  const ControlParseResult route = parse(goal_request(poses(2)));
  ASSERT_TRUE(route.ok) << route.detail;
  ASSERT_EQ(route.event.poses.size(), 2u);
  EXPECT_DOUBLE_EQ(route.event.poses[1].x, 1.5);
}

TEST(NavGoalProtocolTest, YawDefaultsToZeroWhenAbsent)
{
  const ControlParseResult result = parse(goal_request("[{\"x\":0.0,\"y\":0.0}]"));
  ASSERT_TRUE(result.ok) << result.detail;
  ASSERT_EQ(result.event.poses.size(), 1u);
  EXPECT_DOUBLE_EQ(result.event.poses[0].yaw, 0.0);
}

TEST(NavGoalProtocolTest, RejectsFramePoseCountAndSizeOutsideTheContract)
{
  EXPECT_EQ(parse(goal_request(poses(1), "odom")).error_code, "invalid_message");
  EXPECT_EQ(parse(goal_request("[]")).error_code, "invalid_message");
  EXPECT_EQ(parse(goal_request(poses(kNavMaxWaypoints + 1))).error_code, "invalid_message");
  EXPECT_EQ(
    parse("{\"type\":\"nav_goal_request\",\"request_id\":\"n\",\"session_id\":\"s\"}").error_code,
    "invalid_message");
  // 65 poses must be refused rather than silently truncated into a shorter
  // route: the array overflow is reported instead of dropped.
  EXPECT_EQ(parse(goal_request(poses(65))).error_code, "invalid_message");
  EXPECT_TRUE(parse(goal_request(poses(kNavMaxWaypoints))).ok);
}

TEST(NavGoalProtocolTest, RejectsNonFiniteOrMissingCoordinates)
{
  const char * bad[] = {
    "[{\"x\":\"1\",\"y\":0.0}]",
    "[{\"x\":1e999,\"y\":0.0}]",
    "[{\"x\":0.0}]",
    "[{\"x\":0.0,\"y\":0.0,\"yaw\":\"turn\"}]",
    "[1.0]",
  };
  for (const char * pose : bad) {
    EXPECT_EQ(parse(goal_request(pose)).error_code, "invalid_message") << pose;
  }
}

TEST(NavGoalProtocolTest, RequestSizeIsBoundedToFourKilobytes)
{
  std::string payload = goal_request(poses(1));
  const size_t base = payload.size();
  // Spaces inside the JSON are ignored by the parser but still count toward
  // the wire cap: a hostile client cannot pad a request past 4 KB.
  payload.insert(base - 2, std::string(kNavGoalRequestMaxBytes - base + 1, ' '));
  EXPECT_GT(payload.size(), kNavGoalRequestMaxBytes);
  EXPECT_EQ(parse(payload).error_code, "invalid_message");
}

TEST(NavGoalProtocolTest, OperatorAndAdminMayRequestAndCancelViewerMayNot)
{
  EXPECT_TRUE(role_allows(Role::kOperator, ControlEventType::kNavGoal));
  EXPECT_TRUE(role_allows(Role::kAdmin, ControlEventType::kNavGoal));
  EXPECT_TRUE(role_allows(Role::kOperator, ControlEventType::kNavCancel));
  EXPECT_TRUE(role_allows(Role::kAdmin, ControlEventType::kNavCancel));
  EXPECT_FALSE(role_allows(Role::kViewer, ControlEventType::kNavGoal));
  EXPECT_FALSE(role_allows(Role::kViewer, ControlEventType::kNavCancel));
  EXPECT_FALSE(role_allows(Role::kNone, ControlEventType::kNavGoal));
}

TEST(NavGoalProtocolTest, ResultsCarryTheNavigationFieldsForAcceptAndRefusal)
{
  ControlEvent event;
  event.type = ControlEventType::kNavGoal;
  event.request_id = "n1";
  event.session_id = "s1";
  event.poses.push_back(NavPose{1.0, 2.0, 0.0});
  event.poses.push_back(NavPose{3.0, 4.0, 0.5});
  const auto refused = make_error_reply(event, "busy", "a goal is active");
  EXPECT_EQ(refused.type, "nav_goal_result");
  EXPECT_TRUE(refused.nav_fields);
  EXPECT_EQ(refused.waypoint_count, 2);
  const std::string json = refused.to_json();
  EXPECT_NE(json.find("\"type\":\"nav_goal_result\""), std::string::npos) << json;
  EXPECT_NE(json.find("\"accepted\":false"), std::string::npos) << json;
  EXPECT_NE(json.find("\"reason\":\"busy\""), std::string::npos) << json;
  EXPECT_NE(json.find("\"waypoint_count\":2"), std::string::npos) << json;
  EXPECT_NE(json.find("\"nav_state\""), std::string::npos) << json;
  EXPECT_NE(json.find("\"active_goal_id\""), std::string::npos) << json;

  ControlEvent cancel;
  cancel.type = ControlEventType::kNavCancel;
  cancel.request_id = "c1";
  cancel.session_id = "s1";
  const auto cancel_refused = make_error_reply(cancel, "invalid_state");
  EXPECT_EQ(cancel_refused.type, "nav_cancel_result");
  EXPECT_TRUE(cancel_refused.nav_fields);
  EXPECT_NE(
    cancel_refused.to_json().find("\"type\":\"nav_cancel_result\""),
    std::string::npos);
}
