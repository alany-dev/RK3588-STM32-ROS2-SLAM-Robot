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
#include <limits>
#include <string>

#include "robot_webrtc/common/json/json_object.hpp"
#include "robot_webrtc/control/telemetry/telemetry_state.hpp"

namespace
{
using robot_webrtc::common::JsonObject;
using robot_webrtc::common::JsonValue;
using robot_webrtc::control::TelemetryAudio;
using robot_webrtc::control::TelemetryHealth;
using robot_webrtc::control::TelemetryJoint;
using robot_webrtc::control::TelemetryNav;
using robot_webrtc::control::TelemetryPoint;
using robot_webrtc::control::TelemetryPose;
using robot_webrtc::control::TelemetryState;
using robot_webrtc::control::TelemetryStream;
using robot_webrtc::control::TelemetryStreamConfig;
using robot_webrtc::control::TelemetryVehicle;
using robot_webrtc::control::kTelemetryStateMaxBytes;
using robot_webrtc::control::telemetry_state_json;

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

TelemetryState full_state()
{
  TelemetryState state;
  state.seq = 42;
  state.ts_mono_ms = 123456;
  state.ts_epoch_ms = 1766556000000LL;
  state.session_role = "viewer";
  state.degraded_reasons.push_back(
    robot_webrtc::control::TelemetryDegradedReason{
      "can0_degraded", "can0", 1766556000123LL, "can0=degraded",
      "inspect diagnostics", false});
  state.has_health = true;

  state.pose.frame_id = "map";
  state.pose.x = 1.5;
  state.pose.y = -2.25;
  state.pose.yaw_rad = 0.75;
  state.pose.vx_mps = 0.2;
  state.pose.wz_radps = -0.1;

  state.nav.state = "executing";
  state.nav.goal_id = "goal-1";
  state.nav.source = "web";
  state.nav.goal_distance_m = 3.5;
  state.nav.has_goal = true;
  state.nav.goal = TelemetryPoint{4.0, 5.0, 1.0};
  state.nav.waypoints = {TelemetryPoint{4.0, 5.0, 1.0}, TelemetryPoint{6.0, 7.0, 0.0}};
  state.nav.current_index = 1;
  state.nav.path = {TelemetryPoint{1.0, 2.0, 0.0}, TelemetryPoint{2.0, 3.0, 0.0}};
  state.nav.footprint = {TelemetryPoint{0.1, 0.0, 0.0}, TelemetryPoint{0.0, 0.1, 0.0}};
  state.nav.global_map_version = 2;
  state.nav.local_map_version = 5;

  state.vehicle.speed_mps = 0.15;
  state.vehicle.battery_percent = 87.5;
  state.vehicle.voltage_v = 12.4;
  state.vehicle.charging = true;
  state.vehicle.wheel_speeds_mps[0] = 0.14;
  state.vehicle.wheel_speeds_mps[1] = 0.16;
  state.vehicle.steer_rad = 0.05;
  state.vehicle.joints = {TelemetryJoint{"steering_left_joint", 0.05}};
  state.vehicle.diagnostics_level = 1;
  state.vehicle.diagnostics_summary = "CAN 0x205: stale";
  state.vehicle.estop_latched = false;
  state.vehicle.motion_armed = true;
  state.vehicle.authority_mode = "AUTO";
  state.vehicle.active_controller_id = "";
  state.vehicle.lease_remaining_ms = 0;
  state.vehicle.last_reject_reason = "";
  state.vehicle.last_transition_reason = "startup";
  state.vehicle.speed_limit_mps = 0.2;
  state.vehicle.steer_limit_rad = 0.436;
  state.vehicle.local_override_active = false;
  state.vehicle.control_latency_p95_ms = 12.5;
  state.vehicle.arbiter_latency_p95_ms = 3.5;

  state.health.cpu_avg_percent = 23.5;
  state.health.cpu_per_core = {20.0, 27.0};
  state.health.npu_util_percent = 10.0;
  state.health.npu_freq_mhz = 1000.0;
  state.health.memory_used_mb = 1024.0;
  state.health.memory_total_mb = 4096.0;
  state.health.temperature_c = {45.5, 47.0};
  state.health.network_rx_bps = 1000.0;
  state.health.network_tx_bps = 2000.0;
  state.health.services.av = "ok";
  state.health.services.data = "ok";
  state.health.services.rkaiq = "ok";
  state.health.services.can0 = "degraded";
  state.health.services.audio = "disabled";
  state.health.services.encoder = "ok";
  state.health.services.npu = "unknown";
  state.health.uptime_s = 3600.0;

  state.audio.ptt_active = true;
  state.audio.speaker_muted = false;
  state.audio.mic_muted = true;
  state.audio.volume = 0.8;
  state.audio.degraded = false;
  return state;
}

TEST(TelemetryStateTest, JsonContainsTheFullContract)
{
  const std::string json = telemetry_state_json(full_state());
  ASSERT_LE(json.size(), kTelemetryStateMaxBytes);
  const JsonObject root = parse_object(json);
  JsonValue value;
  ASSERT_TRUE(root.get("schema_version", value));
  EXPECT_DOUBLE_EQ(value.number, 2.0);
  ASSERT_TRUE(root.get("seq", value));
  EXPECT_DOUBLE_EQ(value.number, 42.0);
  ASSERT_TRUE(root.get("ts_mono_ms", value));
  EXPECT_DOUBLE_EQ(value.number, 123456.0);
  ASSERT_TRUE(root.get("ts_epoch_ms", value));
  EXPECT_DOUBLE_EQ(value.number, 1766556000000.0);
  ASSERT_TRUE(root.get("session_role", value));
  EXPECT_EQ(value.text, "viewer");
  ASSERT_TRUE(root.get("degraded_reason", value));
  EXPECT_TRUE(value.is_array());
  EXPECT_NE(value.text.find("\"reason\":\"can0_degraded\""), std::string::npos);
  EXPECT_NE(value.text.find("\"service\":\"can0\""), std::string::npos);
  EXPECT_NE(value.text.find("\"since_ts\":1766556000123"), std::string::npos);
  EXPECT_NE(value.text.find("\"last_error\":\"can0=degraded\""), std::string::npos);
  EXPECT_NE(value.text.find("\"recovery_action\":\"inspect diagnostics\""), std::string::npos);

  const JsonObject pose = nested_object(root, "pose");
  ASSERT_TRUE(pose.get("frame_id", value));
  EXPECT_EQ(value.text, "map");
  ASSERT_TRUE(pose.get("x", value));
  EXPECT_DOUBLE_EQ(value.number, 1.5);
  ASSERT_TRUE(pose.get("yaw_rad", value));
  EXPECT_DOUBLE_EQ(value.number, 0.75);

  const JsonObject nav = nested_object(root, "nav");
  ASSERT_TRUE(nav.get("state", value));
  EXPECT_EQ(value.text, "executing");
  ASSERT_TRUE(nav.get("goal_id", value));
  EXPECT_EQ(value.text, "goal-1");
  ASSERT_TRUE(nav.get("source", value));
  EXPECT_EQ(value.text, "web");
  ASSERT_TRUE(nav.get("current_index", value));
  EXPECT_DOUBLE_EQ(value.number, 1.0);
  ASSERT_TRUE(nav.get("goal", value));
  EXPECT_TRUE(value.is_object());
  ASSERT_TRUE(nav.get("waypoints", value));
  EXPECT_TRUE(value.is_array());
  ASSERT_TRUE(nav.get("path", value));
  EXPECT_TRUE(value.is_array());
  ASSERT_TRUE(nav.get("footprint", value));
  EXPECT_TRUE(value.is_array());
  ASSERT_TRUE(nav.get("global_map_version", value));
  EXPECT_DOUBLE_EQ(value.number, 2.0);
  ASSERT_TRUE(nav.get("local_map_version", value));
  EXPECT_DOUBLE_EQ(value.number, 5.0);

  const JsonObject vehicle = nested_object(root, "vehicle");
  ASSERT_TRUE(vehicle.get("speed_mps", value));
  EXPECT_DOUBLE_EQ(value.number, 0.15);
  ASSERT_TRUE(vehicle.get("battery_percent", value));
  EXPECT_DOUBLE_EQ(value.number, 87.5);
  ASSERT_TRUE(vehicle.get("voltage_v", value));
  EXPECT_DOUBLE_EQ(value.number, 12.4);
  ASSERT_TRUE(vehicle.get("charging", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(vehicle.get("wheel_speeds_mps", value));
  EXPECT_TRUE(value.is_array());
  ASSERT_TRUE(vehicle.get("steer_rad", value));
  EXPECT_DOUBLE_EQ(value.number, 0.05);
  ASSERT_TRUE(vehicle.get("joints", value));
  EXPECT_TRUE(value.is_array());
  ASSERT_TRUE(vehicle.get("diagnostics", value));
  EXPECT_TRUE(value.is_object());
  ASSERT_TRUE(vehicle.get("estop_latched", value));
  ASSERT_TRUE(vehicle.get("motion_armed", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(vehicle.get("authority_mode", value));
  EXPECT_EQ(value.text, "AUTO");
  ASSERT_TRUE(vehicle.get("lease_remaining_ms", value));
  ASSERT_TRUE(vehicle.get("last_reject_reason", value));
  ASSERT_TRUE(vehicle.get("last_transition_reason", value));
  ASSERT_TRUE(vehicle.get("speed_limit_mps", value));
  ASSERT_TRUE(vehicle.get("steer_limit_rad", value));
  ASSERT_TRUE(vehicle.get("local_override_active", value));
  ASSERT_TRUE(vehicle.get("control_latency_p95_ms", value));
  EXPECT_DOUBLE_EQ(value.number, 12.5);

  const JsonObject health = nested_object(root, "health");
  ASSERT_TRUE(health.get("cpu", value));
  EXPECT_TRUE(value.is_object());
  ASSERT_TRUE(health.get("npu", value));
  EXPECT_TRUE(value.is_object());
  ASSERT_TRUE(health.get("memory", value));
  EXPECT_TRUE(value.is_object());
  ASSERT_TRUE(health.get("temperature_c", value));
  EXPECT_TRUE(value.is_array());
  ASSERT_TRUE(health.get("network", value));
  EXPECT_TRUE(value.is_object());
  const JsonObject services = nested_object(health, "services");
  ASSERT_TRUE(services.get("av", value));
  EXPECT_EQ(value.text, "ok");
  ASSERT_TRUE(services.get("data", value));
  EXPECT_EQ(value.text, "ok");
  ASSERT_TRUE(services.get("rkaiq", value));
  ASSERT_TRUE(services.get("can0", value));
  EXPECT_EQ(value.text, "degraded");
  ASSERT_TRUE(services.get("audio", value));
  ASSERT_TRUE(services.get("encoder", value));
  ASSERT_TRUE(services.get("npu", value));
  ASSERT_TRUE(health.get("uptime_s", value));

  const JsonObject audio = nested_object(root, "audio");
  ASSERT_TRUE(audio.get("ptt_active", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(audio.get("speaker_muted", value));
  EXPECT_FALSE(value.boolean);
  ASSERT_TRUE(audio.get("mic_muted", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(audio.get("volume", value));
  EXPECT_DOUBLE_EQ(value.number, 0.8);
  ASSERT_TRUE(audio.get("degraded", value));

  // Data must not subscribe to or forward AV perception / media latency.
  for (const char * forbidden : {"media", "perception", "frame_meta", "av-control"}) {
    EXPECT_EQ(json.find(forbidden), std::string::npos) << forbidden;
  }
}

TEST(TelemetryStateTest, StreamSequenceIsMonotonicAndHealthIsGatedAtOneHertz)
{
  TelemetryStream stream(TelemetryStreamConfig{1'000'000'000LL, kTelemetryStateMaxBytes});
  stream.begin_tick(0, 1000);
  EXPECT_EQ(stream.seq(), 1u);
  EXPECT_TRUE(stream.health_due(0));
  stream.mark_health_sent(0);
  stream.state().pose.x = 1.25;

  stream.begin_tick(100'000'000LL, 1001);
  EXPECT_EQ(stream.seq(), 2u);
  EXPECT_FALSE(stream.health_due(100'000'000LL));
  const std::string without_health = stream.render("operator", false);
  EXPECT_EQ(without_health.find("\"health\""), std::string::npos);
  EXPECT_NE(without_health.find("\"session_role\":\"operator\""), std::string::npos);
  EXPECT_NE(without_health.find("\"seq\":2"), std::string::npos);
  EXPECT_NE(without_health.find("\"x\":1.2500"), std::string::npos);

  stream.begin_tick(1'000'000'000LL, 1002);
  EXPECT_TRUE(stream.health_due(1'000'000'000LL));
  const std::string with_health = stream.render("viewer", true);
  EXPECT_NE(with_health.find("\"health\""), std::string::npos);
  EXPECT_NE(with_health.find("\"session_role\":\"viewer\""), std::string::npos);
  EXPECT_NE(with_health.find("\"seq\":3"), std::string::npos);
}

TEST(TelemetryStateTest, OversizeStateIsTruncatedButStillValidJsonAndBounded)
{
  TelemetryState state = full_state();
  state.nav.path.reserve(10000);
  for (int i = 0; i < 10000; ++i) {
    state.nav.path.push_back(
      TelemetryPoint{static_cast<double>(i), static_cast<double>(i) * 0.5, 0.0});
  }
  for (int i = 0; i < 500; ++i) {
    state.nav.waypoints.push_back(TelemetryPoint{static_cast<double>(i), 0.0, 0.0});
    state.nav.footprint.push_back(TelemetryPoint{0.1, 0.2, 0.0});
  }
  for (int i = 0; i < 100; ++i) {
    state.vehicle.joints.push_back(TelemetryJoint{"joint_" + std::to_string(i), 0.1});
    state.health.temperature_c.push_back(40.0 + static_cast<double>(i));
    state.health.cpu_per_core.push_back(10.0);
  }
  state.vehicle.diagnostics_summary = std::string(5000, 'x');
  state.vehicle.last_reject_reason = std::string(5000, 'y');

  const std::string json = telemetry_state_json(state, kTelemetryStateMaxBytes);
  ASSERT_LE(json.size(), kTelemetryStateMaxBytes);
  const JsonObject root = parse_object(json);
  JsonValue value;
  ASSERT_TRUE(root.get("truncated", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(root.get("pose", value));
  ASSERT_TRUE(root.get("nav", value));
  ASSERT_TRUE(root.get("vehicle", value));
  ASSERT_TRUE(root.get("audio", value));
}

TEST(TelemetryStateTest, NonFiniteNumbersBecomeZero)
{
  TelemetryState state = full_state();
  state.pose.x = std::numeric_limits<double>::quiet_NaN();
  state.vehicle.speed_mps = std::numeric_limits<double>::infinity();
  state.nav.goal_distance_m = -std::numeric_limits<double>::infinity();
  const std::string json = telemetry_state_json(state);
  EXPECT_EQ(json.find("nan"), std::string::npos);
  EXPECT_EQ(json.find("inf"), std::string::npos);
  const JsonObject root = parse_object(json);
  const JsonObject pose = nested_object(root, "pose");
  JsonValue value;
  ASSERT_TRUE(pose.get("x", value));
  EXPECT_DOUBLE_EQ(value.number, 0.0);
}
}  // namespace
