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

#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>

#include "robot_webrtc/control_arbiter.hpp"
#include "robot_webrtc/control_protocol.hpp"
#include "robot_webrtc/control_session.hpp"
#include "robot_webrtc/signaling_client.hpp"
#include "robot_webrtc/webrtc_data_session.hpp"

namespace robot_webrtc
{
// The Data node's gate: one motion authority for the whole robot.
//
// It owns the only writer of /cmd_vel_selected (see
// .scratch/robot-webrtc/issues/12-control-arbitration.md), accepts Nav2
// commands from /cmd_vel_nav only while AUTO, and turns a browser's
// control/motion DataChannels into either motion intent or an explicit
// rejection.  /cmd_vel itself is never touched here: collision_monitor stays
// its single writer.
class CommandArbiterNode : public rclcpp::Node
{
public:
  explicit CommandArbiterNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~CommandArbiterNode() override;

private:
  void declare_parameters();
  void load_parameters();
  bool streaming_enabled() const;

  void open_signaling();
  void close_signaling();
  bool on_offer(const SignalingMessage & message);
  void on_signaling_reply(const SignalingMessage & message);
  void register_data_session(const std::string & session_id);
  void drop_data_session(const std::string & session_id, int64_t now_ns);

  void on_tick();
  void publish_selected(int64_t now_ns);
  void publish_startup_zero(int64_t now_ns);
  void publish_auxiliary(int64_t now_ns);
  void publish_telemetry(int64_t now_ns);
  std::string state_descriptor(const ControlState & state) const;

  void on_nav_command(const geometry_msgs::msg::Twist & twist);
  void on_odom(const nav_msgs::msg::Odometry & odom);
  void on_diagnostics(const diagnostic_msgs::msg::DiagnosticArray & array);

  int64_t monotonic_ns() const;
  int64_t wall_ns() const;
  void request_estop(const std::string & reason, int64_t now_ns);
  void publish_estop_state(bool engaged);

  std::string robot_id_ = "robot";
  std::string signaling_url_;
  std::string signaling_device_id_;
  std::string signaling_secret_;
  std::string jwt_secret_;
  bool allow_unverified_sessions_ = false;
  bool streaming_ = true;
  std::vector<std::string> ice_servers_;
  // The bringup seam between Nav2 and the chassis lives entirely in these two
  // names: controller_server publishes the first, velocity_smoother reads the
  // second (see robot_bringup/launch/nav2_navigation_launch.py).
  std::string nav_command_topic_ = "/cmd_vel_nav";
  std::string selected_command_topic_ = "/cmd_vel_selected";
  double tick_period_s_ = 0.02;
  double telemetry_period_s_ = 0.2;
  double chassis_period_s_ = 0.05;
  ArbiterParams params_;

  ControlArbiter arbiter_;
  std::unique_ptr<ControlSessionManager> sessions_;
  std::unique_ptr<WebRtcDataSession> rtc_;
  std::unique_ptr<SignalingClient> signaling_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr selected_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr gimbal_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr steer_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr telemetry_pub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr telemetry_timer_;

  LatencyStats latency_;
  // Set by a motion frame, consumed by the next publish: the arbiter's own
  // latency is the gap between the two (criterion ⑤, arbiter p95 <= 20 ms).
  std::atomic<bool> control_action_{false};
  std::atomic<int64_t> control_action_ns_{0};

  int64_t last_chassis_publish_ns_ = 0;
  int64_t last_selected_publish_ns_ = 0;
  std::string last_published_telemetry_;
  bool estop_request_published_ = false;
  bool last_estop_published_ = false;
  bool local_estop_ = false;
  bool gateway_estop_latched_ = false;
  bool gateway_seen_ = false;
  int64_t last_gateway_estop_ns_ = 0;
};
}  // namespace robot_webrtc
