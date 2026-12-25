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

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "robot_webrtc/control/node/control_node.hpp"

// The node's topic contract, exercised through a real node pair.  The arbiter's
// state machine is covered by unit tests; what only a live graph shows is that
// the documented names exist, that the E-stop gate reaches the selected twist,
// and that telemetry is latched so a late subscriber still sees the state.

namespace
{
using namespace std::chrono_literals;

constexpr int kWaitAttempts = 400;


diagnostic_msgs::msg::DiagnosticArray estop_report(const std::string & requested)
{
  diagnostic_msgs::msg::DiagnosticArray array;
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "Emergency Stop";
  diagnostic_msgs::msg::KeyValue key;
  key.key = "requested";
  key.value = requested;
  status.values.push_back(key);
  array.status.push_back(status);
  return array;
}

TEST(DataNodeTopics, PublishesTheControlContractAndGatesOnEstop)
{
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("streaming", false)});
  auto node = std::make_shared<robot_webrtc::control::ControlNode>(options);
  auto driver = std::make_shared<rclcpp::Node>("control_contract_driver");

  // A transient_local subscriber that joins later must still receive the state:
  // the console reads the latest authority after a page reload, not from now on.
  std::vector<std::string> states;
  std::vector<double> selected;
  const auto state_qos = rclcpp::QoS(1).transient_local();
  auto state_sub = driver->create_subscription<std_msgs::msg::String>(
    "/robot_webrtc/control_state", state_qos,
    [&states](const std_msgs::msg::String & message) {
      states.push_back(message.data);
    });
  auto selected_sub = driver->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel_selected", 10,
    [&selected](const geometry_msgs::msg::Twist & message) {
      selected.push_back(message.linear.x);
    });
  auto nav_pub = driver->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_nav", 10);
  auto diagnostics_pub =
    driver->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

  // Two executors on two threads: the node's 20 ms arbitration tick has to keep
  // running while the driver publishes.
  rclcpp::executors::SingleThreadedExecutor node_executor;
  rclcpp::executors::SingleThreadedExecutor driver_executor;
  node_executor.add_node(node);
  driver_executor.add_node(driver);
  std::thread node_spin([&node_executor]() {node_executor.spin();});
  std::thread driver_spin([&driver_executor]() {driver_executor.spin();});
  const auto wait_for = [](auto done) {
      for (int attempt = 0; attempt < kWaitAttempts; ++attempt) {
        if (done()) {
          return true;
        }
        std::this_thread::sleep_for(10ms);
      }
      return false;
    };

  ASSERT_TRUE(wait_for([&states]() {return !states.empty();}));
  EXPECT_NE(states.front().find("\"authority_mode\":\"AUTO\""), std::string::npos);
  EXPECT_NE(states.front().find("\"control_latency_ms_p95\""), std::string::npos);
  EXPECT_NE(states.front().find("\"arbiter_latency_ms_p95\""), std::string::npos);

  // Nav2's command is the selection while the arbiter holds AUTO authority.
  geometry_msgs::msg::Twist command;
  command.linear.x = 0.15;
  ASSERT_TRUE(
    wait_for(
      [&]() {
        nav_pub->publish(command);
        return !selected.empty() && selected.back() > 0.1;
      }));

  // The gateway reports the physical E-stop: the selection must be a hard zero
  // even though Nav2 keeps asking for 0.15 m/s.
  auto report = estop_report("engaged");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        diagnostics_pub->publish(report);
        return !states.empty() && states.back().find("\"estop_latched\":true") != std::string::npos;
      }));
  selected.clear();
  ASSERT_TRUE(
    wait_for(
      [&]() {
        nav_pub->publish(command);
        return !selected.empty();
      }));
  for (const double value : selected) {
    EXPECT_DOUBLE_EQ(value, 0.0);
  }

  // Releasing the hardware latch clears the state but never re-arms motion.
  report = estop_report("released");
  ASSERT_TRUE(
    wait_for(
      [&]() {
        diagnostics_pub->publish(report);
        return states.back().find("\"estop_latched\":false") != std::string::npos;
      }));
  EXPECT_NE(states.back().find("\"motion_armed\":false"), std::string::npos);

  rclcpp::shutdown();
  node_spin.join();
  driver_spin.join();
  node.reset();
  driver.reset();
}

TEST(DataNodeTopics, DeclaresTelemetryParametersAndInputSubscriptions)
{
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {
      rclcpp::Parameter("streaming", false),
      rclcpp::Parameter("telemetry_board_health_enabled", false)});
  auto node = std::make_shared<robot_webrtc::control::ControlNode>(options);

  // Telemetry streaming parameters are declared with the config-owned defaults.
  EXPECT_DOUBLE_EQ(node->get_parameter("telemetry_state_period_s").as_double(), 0.1);
  EXPECT_DOUBLE_EQ(node->get_parameter("telemetry_health_period_s").as_double(), 1.0);
  EXPECT_EQ(node->get_parameter("telemetry_max_bytes").as_int(), 16 * 1024);
  EXPECT_EQ(node->get_parameter("telemetry_map_chunk_bytes").as_int(), 32 * 1024);
  EXPECT_DOUBLE_EQ(node->get_parameter("telemetry_local_map_max_hz").as_double(), 4.0);
  EXPECT_DOUBLE_EQ(
    node->get_parameter("telemetry_wheel_track_width_m").as_double(), 0.195);
  EXPECT_FALSE(node->get_parameter("telemetry_board_health_enabled").as_bool());

  // The ROS inputs telemetry-state/map are built from exist on the graph.
  const char * topics[] = {
    "/battery_state", "/joint_states", "/map", "/local_costmap/costmap",
    "/plan", "/local_costmap/published_footprint", "/goal_pose",
    "/robot_webrtc/audio_state"};
  for (const char * topic : topics) {
    EXPECT_GE(node->get_subscriptions_info_by_topic(topic).size(), 1u) << topic;
  }

  // Data must not subscribe to or forward AV perception or media telemetry.
  const char * forbidden[] = {
    "/robot_webrtc/av/perception", "/robot_webrtc/av/control",
    "/robot_webrtc/av/image_raw", "/robot_webrtc/av/camera_info"};
  for (const char * topic : forbidden) {
    EXPECT_TRUE(node->get_subscriptions_info_by_topic(topic).empty()) << topic;
  }

  rclcpp::shutdown();
  node.reset();
}

TEST(DataNodeTopics, DeclaresTheNavigationGoalParametersAndActionStatusStreams)
{
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {
      rclcpp::Parameter("streaming", false),
      rclcpp::Parameter("telemetry_board_health_enabled", false)});
  auto node = std::make_shared<robot_webrtc::control::ControlNode>(options);

  // Ticket 15: defaults live in NavGoalServiceConfig and are declared with the
  // node's single source of default values.
  EXPECT_EQ(node->get_parameter("nav_goal_frame_id").as_string(), "map");
  EXPECT_DOUBLE_EQ(node->get_parameter("nav_goal_response_timeout_s").as_double(), 5.0);
  EXPECT_DOUBLE_EQ(node->get_parameter("nav_goal_retire_repeat_s").as_double(), 0.25);
  EXPECT_DOUBLE_EQ(node->get_parameter("nav_goal_pending_grace_s").as_double(), 2.0);

  // The two Nav2 action status streams are subscribed while actions are on;
  // `/goal_pose` is the RViz input tracked by the same arbitration.
  EXPECT_GE(
    node->get_subscriptions_info_by_topic("navigate_to_pose/_action/status").size(), 1u);
  EXPECT_GE(
    node->get_subscriptions_info_by_topic("navigate_through_poses/_action/status").size(),
    1u);
  EXPECT_GE(node->get_subscriptions_info_by_topic("/goal_pose").size(), 1u);

  rclcpp::shutdown();
  node.reset();
}
}  // namespace
