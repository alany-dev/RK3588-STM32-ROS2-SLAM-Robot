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
}  // namespace
