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
#include <vector>

#include <action_msgs/msg/goal_status.hpp>
#include <action_msgs/msg/goal_status_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "robot_webrtc/common/json/json_object.hpp"
#include "robot_webrtc/control/node/telemetry_publisher.hpp"

namespace
{
using robot_webrtc::common::JsonObject;
using robot_webrtc::common::JsonValue;
using robot_webrtc::control::ArbiterParams;
using robot_webrtc::control::ControlState;
using robot_webrtc::control::TelemetryPoint;
using robot_webrtc::control::TelemetryPublisher;
using robot_webrtc::control::TelemetryPublisherConfig;
using robot_webrtc::control::kMapChunkMaxBytes;
using robot_webrtc::control::kTelemetryStateMaxBytes;

JsonObject parse_object(const std::string & text)
{
  JsonObject object;
  std::string error;
  EXPECT_TRUE(object.parse(text.data(), text.size(), error)) << error;
  return object;
}

JsonObject nested_object(const JsonObject & parent, const char * key)
{
  JsonValue value;
  EXPECT_TRUE(parent.get(key, value));
  EXPECT_TRUE(value.is_object()) << key;
  return parse_object(value.text);
}

void fill_global_map(nav_msgs::msg::OccupancyGrid & grid, int8_t occupied_cell)
{
  grid.header.frame_id = "map";
  grid.info.width = 16;
  grid.info.height = 16;
  grid.info.resolution = 0.05f;
  grid.info.origin.position.x = -0.4;
  grid.info.origin.position.y = -0.4;
  grid.data.assign(16 * 16, 0);
  grid.data[static_cast<size_t>(occupied_cell)] = 100;
}

void fill_local_map(nav_msgs::msg::OccupancyGrid & grid, int8_t occupied_cell)
{
  grid.header.frame_id = "odom";
  grid.info.width = 60;
  grid.info.height = 60;
  grid.info.resolution = 0.05f;
  grid.info.origin.position.x = -1.5;
  grid.info.origin.position.y = -1.5;
  grid.data.assign(60 * 60, 0);
  grid.data[static_cast<size_t>(occupied_cell)] = 100;
}

TEST(TelemetryPublisherTest, BuildsTheFullStateFromRosInputs)
{
  TelemetryPublisherConfig config;
  config.board_health_enabled = false;
  TelemetryPublisher publisher(config);

  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "odom";
  odom.child_frame_id = "base_footprint";
  odom.pose.pose.position.x = 1.0;
  odom.pose.pose.position.y = 2.0;
  odom.pose.pose.orientation.z = std::sin(0.5 / 2.0);
  odom.pose.pose.orientation.w = std::cos(0.5 / 2.0);
  odom.twist.twist.linear.x = 0.3;
  odom.twist.twist.angular.z = 0.1;
  publisher.update_odom(odom);
  publisher.set_pose_in_map(10.0, 20.0, 0.5, true, "map");

  sensor_msgs::msg::BatteryState battery;
  battery.percentage = 0.8F;
  battery.voltage = 12.6F;
  battery.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
  publisher.update_battery(battery);

  sensor_msgs::msg::JointState joints;
  joints.name = {"steering_left_joint"};
  joints.position = {0.2};
  publisher.update_joints(joints);

  diagnostic_msgs::msg::DiagnosticArray diagnostics;
  {
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "robot_webrtc_av";
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = "running";
    auto add = [&status](const char * key, const char * value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        status.values.push_back(kv);
      };
    add("encode.available", "true");
    add("audio.available", "true");
    add("rknn.available", "true");
    add("capture.enabled", "true");
    add("capture.running", "true");
    diagnostics.status.push_back(status);
  }
  {
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "CAN 0x205 Status+Battery";
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = "Status frame stale (>3s)";
    diagnostics.status.push_back(status);
  }
  publisher.update_diagnostics(diagnostics);
  publisher.update_audio_json(
    "{\"ptt_active\":true,\"speaker_muted\":false,\"mic_muted\":true,"
    "\"volume\":0.5,\"degraded\":false}");

  nav_msgs::msg::OccupancyGrid global_map;
  fill_global_map(global_map, 17);
  publisher.update_global_map(global_map);
  nav_msgs::msg::OccupancyGrid local_map;
  fill_local_map(local_map, 100);
  publisher.update_local_map(local_map);
  publisher.set_map_to_odom(0.25, -0.5, 0.05, true);

  nav_msgs::msg::Path path;
  for (int i = 0; i < 2; ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = static_cast<double>(i);
    pose.pose.position.y = static_cast<double>(i) + 1.0;
    path.poses.push_back(pose);
  }
  publisher.update_nav_path(path);

  geometry_msgs::msg::PolygonStamped footprint;
  for (int i = 0; i < 4; ++i) {
    geometry_msgs::msg::Point32 point;
    point.x = static_cast<float>(i) * 0.1F;
    point.y = 0.0F;
    footprint.polygon.points.push_back(point);
  }
  publisher.update_nav_footprint(footprint);

  geometry_msgs::msg::PoseStamped goal_pose;
  goal_pose.pose.position.x = 5.0;
  goal_pose.pose.position.y = 6.0;
  goal_pose.pose.orientation.z = std::sin(0.5 / 2.0);
  goal_pose.pose.orientation.w = std::cos(0.5 / 2.0);
  publisher.update_goal_pose(goal_pose);

  action_msgs::msg::GoalStatusArray statuses;
  action_msgs::msg::GoalStatus status;
  status.status = action_msgs::msg::GoalStatus::STATUS_EXECUTING;
  status.goal_info.goal_id.uuid = {0xab, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xcd};
  status.goal_info.stamp.sec = 1;
  statuses.status_list.push_back(status);
  publisher.update_nav_status(statuses);

  ControlState control;
  control.mode = robot_webrtc::control::AuthorityMode::kAuto;
  control.motion_armed = true;
  control.last_transition_reason = "startup";
  ArbiterParams params;
  publisher.update_control_state(control, params, 0, 12.5, 3.5, false);

  publisher.tick(0, 1'000'000'000'000LL);
  ASSERT_TRUE(publisher.health_was_due_this_tick());
  const std::string json = publisher.state_json("operator", true);
  ASSERT_LE(json.size(), kTelemetryStateMaxBytes);
  const JsonObject root = parse_object(json);
  JsonValue value;
  ASSERT_TRUE(root.get("schema_version", value));
  ASSERT_TRUE(root.get("seq", value));
  EXPECT_DOUBLE_EQ(value.number, 1.0);
  ASSERT_TRUE(root.get("session_role", value));
  EXPECT_EQ(value.text, "operator");

  const JsonObject pose = nested_object(root, "pose");
  ASSERT_TRUE(pose.get("frame_id", value));
  EXPECT_EQ(value.text, "map");
  ASSERT_TRUE(pose.get("x", value));
  EXPECT_DOUBLE_EQ(value.number, 10.0);
  ASSERT_TRUE(pose.get("vx_mps", value));
  EXPECT_DOUBLE_EQ(value.number, 0.3);

  const JsonObject nav = nested_object(root, "nav");
  ASSERT_TRUE(nav.get("state", value));
  EXPECT_EQ(value.text, "executing");
  ASSERT_TRUE(nav.get("goal_id", value));
  EXPECT_EQ(value.text, "ab0100000000000000000000000000cd");
  ASSERT_TRUE(nav.get("source", value));
  EXPECT_EQ(value.text, "rviz");
  ASSERT_TRUE(nav.get("current_index", value));
  EXPECT_DOUBLE_EQ(value.number, 0.0);
  ASSERT_TRUE(nav.get("waypoints", value));
  EXPECT_TRUE(value.is_array());
  ASSERT_TRUE(nav.get("path", value));
  EXPECT_TRUE(value.is_array());
  ASSERT_TRUE(nav.get("footprint", value));
  EXPECT_TRUE(value.is_array());
  ASSERT_TRUE(nav.get("global_map_version", value));
  EXPECT_DOUBLE_EQ(value.number, 1.0);
  ASSERT_TRUE(nav.get("local_map_version", value));
  EXPECT_DOUBLE_EQ(value.number, 1.0);

  const JsonObject vehicle = nested_object(root, "vehicle");
  ASSERT_TRUE(vehicle.get("speed_mps", value));
  EXPECT_DOUBLE_EQ(value.number, 0.3);
  ASSERT_TRUE(vehicle.get("battery_percent", value));
  EXPECT_DOUBLE_EQ(value.number, 80.0);
  ASSERT_TRUE(vehicle.get("charging", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(vehicle.get("steer_rad", value));
  EXPECT_DOUBLE_EQ(value.number, 0.2);
  ASSERT_TRUE(vehicle.get("estop_latched", value));
  ASSERT_TRUE(vehicle.get("motion_armed", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(vehicle.get("authority_mode", value));
  EXPECT_EQ(value.text, "AUTO");
  ASSERT_TRUE(vehicle.get("control_latency_p95_ms", value));
  EXPECT_DOUBLE_EQ(value.number, 12.5);

  const JsonObject health = nested_object(root, "health");
  const JsonObject services = nested_object(health, "services");
  ASSERT_TRUE(services.get("av", value));
  EXPECT_EQ(value.text, "ok");
  ASSERT_TRUE(services.get("can0", value));
  EXPECT_EQ(value.text, "degraded");
  ASSERT_TRUE(services.get("encoder", value));
  EXPECT_EQ(value.text, "ok");
  ASSERT_TRUE(services.get("audio", value));
  EXPECT_EQ(value.text, "ok");
  ASSERT_TRUE(services.get("rkaiq", value));
  EXPECT_EQ(value.text, "ok");
  ASSERT_TRUE(services.get("npu", value));
  EXPECT_EQ(value.text, "ok");

  const JsonObject audio = nested_object(root, "audio");
  ASSERT_TRUE(audio.get("ptt_active", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(audio.get("mic_muted", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(audio.get("volume", value));
  EXPECT_DOUBLE_EQ(value.number, 0.5);

  EXPECT_EQ(json.find("media"), std::string::npos);
  EXPECT_EQ(json.find("perception"), std::string::npos);

  // Map snapshots were built on the tick and stay within the 32 KB chunk cap.
  ASSERT_TRUE(publisher.maps().has("global"));
  ASSERT_TRUE(publisher.maps().has("local"));
  for (const auto & chunk : publisher.maps().chunks("global")) {
    EXPECT_LE(chunk.size(), kMapChunkMaxBytes);
  }
  for (const auto & chunk : publisher.maps().chunks("local")) {
    EXPECT_LE(chunk.size(), kMapChunkMaxBytes);
  }
}

TEST(TelemetryPublisherTest, HealthIsOneHertzAndSeqAdvancesEveryTick)
{
  TelemetryPublisherConfig config;
  config.board_health_enabled = false;
  TelemetryPublisher publisher(config);
  publisher.tick(0, 1'000'000'000'000LL);
  EXPECT_TRUE(publisher.health_was_due_this_tick());
  EXPECT_NE(publisher.state_json("viewer", true).find("\"health\""), std::string::npos);
  publisher.tick(100'000'000LL, 1'000'100'000'000LL);
  EXPECT_FALSE(publisher.health_was_due_this_tick());
  const std::string second = publisher.state_json("viewer", false);
  EXPECT_EQ(second.find("\"health\""), std::string::npos);
  EXPECT_NE(second.find("\"seq\":2"), std::string::npos);
  publisher.tick(1'000'000'000LL, 1'001'000'000'000LL);
  EXPECT_TRUE(publisher.health_was_due_this_tick());
  EXPECT_NE(publisher.state_json("viewer", true).find("\"health\""), std::string::npos);
}

TEST(TelemetryPublisherTest, LocalMapUpdatesAreThrottledToTwoToFiveHertz)
{
  TelemetryPublisherConfig config;
  config.board_health_enabled = false;
  config.local_map_max_hz = 4.0;
  TelemetryPublisher publisher(config);
  nav_msgs::msg::OccupancyGrid local_map;
  fill_local_map(local_map, 1);
  publisher.update_local_map(local_map);
  publisher.tick(0, 0);
  ASSERT_EQ(publisher.maps().version("local"), 1u);
  uint64_t last_version = 1;
  for (int step = 1; step <= 10; ++step) {
    fill_local_map(local_map, static_cast<int8_t>(step + 1));
    publisher.update_local_map(local_map);
    publisher.tick(
      static_cast<int64_t>(step) * 100'000'000LL,
      static_cast<int64_t>(step) * 100'000'000LL);
    const uint64_t version = publisher.maps().version("local");
    // Builds happen only every 250 ms (4 Hz) while maps change.
    if (step == 1 || step == 2) {
      EXPECT_EQ(version, last_version) << step;
    } else if (step == 3) {
      EXPECT_EQ(version, last_version + 1) << step;
      last_version = version;
    }
    if (step == 6) {
      EXPECT_EQ(version, last_version + 1) << step;
      last_version = version;
    }
    if (step == 9) {
      EXPECT_EQ(version, last_version + 1) << step;
      last_version = version;
    }
  }
}

TEST(TelemetryPublisherTest, Ticket15NavGoalHooksUpdateTheEcho)
{
  TelemetryPublisher publisher;
  publisher.set_nav_goal(
    {TelemetryPoint{1.0, 2.0, 0.0}, TelemetryPoint{3.0, 4.0, 0.5}}, "web", "web-1");
  publisher.set_nav_current_index(1);
  publisher.set_nav_state("executing");
  publisher.tick(0, 0);
  const std::string json = publisher.state_json("operator", true);
  const JsonObject root = parse_object(json);
  const JsonObject nav = nested_object(root, "nav");
  JsonValue value;
  ASSERT_TRUE(nav.get("goal_id", value));
  EXPECT_EQ(value.text, "web-1");
  ASSERT_TRUE(nav.get("source", value));
  EXPECT_EQ(value.text, "web");
  ASSERT_TRUE(nav.get("current_index", value));
  EXPECT_DOUBLE_EQ(value.number, 1.0);
  ASSERT_TRUE(nav.get("state", value));
  EXPECT_EQ(value.text, "executing");
  ASSERT_TRUE(nav.get("waypoints", value));
  EXPECT_TRUE(value.is_array());
}

TEST(TelemetryPublisherTest, DegradeDiagnosticsFeedStructuredServicesAndAvOffline)
{
  TelemetryPublisherConfig config;
  config.board_health_enabled = false;
  TelemetryPublisher publisher(config);
  diagnostic_msgs::msg::DiagnosticArray diagnostics;
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "robot_webrtc_av";
  status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
  auto add = [&status](const char * key, const char * value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      status.values.push_back(kv);
    };
  add("degrade.services.capture", "ok");
  add("degrade.services.isp", "ok");
  add("degrade.services.rga", "degraded");
  add("degrade.services.eis", "ok");
  add("degrade.services.mpp", "degraded");
  add("degrade.services.rknn", "ok");
  add("degrade.services.audio", "disabled");
  add("degrade.services.webrtc", "ok");
  add("degrade.count", "1");
  add("degrade.0.reason", "encode_sw_fallback");
  add("degrade.0.service", "mpp");
  add("degrade.0.since_ts", "1766556000123");
  add("degrade.0.last_error", "MPP init failed");
  add("degrade.0.recovery_action", "probe MPP primary");
  add("degrade.0.manual_hold", "true");
  diagnostics.status.push_back(status);
  publisher.update_diagnostics(diagnostics, 5'000'000'000LL);
  publisher.tick(5'000'000'000LL, 1'766'556'000'123LL);
  const JsonObject root = parse_object(publisher.state_json("operator", true));
  JsonValue value;
  ASSERT_TRUE(root.get("degraded_reason", value));
  EXPECT_TRUE(value.is_array());
  EXPECT_NE(value.text.find("\"reason\":\"encode_sw_fallback\""), std::string::npos);
  EXPECT_NE(value.text.find("\"since_ts\":1766556000123"), std::string::npos);
  EXPECT_NE(value.text.find("\"last_error\":\"MPP init failed\""), std::string::npos);
  EXPECT_NE(value.text.find("\"recovery_action\":\"probe MPP primary\""), std::string::npos);
  EXPECT_NE(value.text.find("\"manual_hold\":true"), std::string::npos);
  const JsonObject health = nested_object(root, "health");
  const JsonObject services = nested_object(health, "services");
  ASSERT_TRUE(services.get("rga", value));
  EXPECT_EQ(value.text, "degraded");
  ASSERT_TRUE(services.get("mpp", value));
  EXPECT_EQ(value.text, "degraded");
  ASSERT_TRUE(services.get("encoder", value));
  EXPECT_EQ(value.text, "degraded");
  ASSERT_TRUE(services.get("audio", value));
  EXPECT_EQ(value.text, "disabled");

  publisher.tick(9'000'000'000LL, 1'766'556'004'000LL);
  const JsonObject offline_root =
    parse_object(publisher.state_json("operator", true));
  ASSERT_TRUE(offline_root.get("degraded_reason", value));
  EXPECT_NE(value.text.find("\"reason\":\"av_offline\""), std::string::npos);
  const JsonObject offline_health = nested_object(offline_root, "health");
  const JsonObject offline_services = nested_object(offline_health, "services");
  ASSERT_TRUE(offline_services.get("capture", value));
  EXPECT_EQ(value.text, "disabled");

  publisher.update_diagnostics(diagnostics, 10'000'000'000LL);
  publisher.tick(10'000'000'000LL, 1'766'556'005'000LL);
  const JsonObject recovered_root =
    parse_object(publisher.state_json("operator", true));
  ASSERT_TRUE(recovered_root.get("degraded_reason", value));
  EXPECT_EQ(value.text.find("av_offline"), std::string::npos);
}
}  // namespace
