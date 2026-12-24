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

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <action_msgs/msg/goal_status_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>

#include "robot_webrtc/control/arbiter/control_arbiter.hpp"
#include "robot_webrtc/control/protocol/control_protocol.hpp"
#include "robot_webrtc/control/session/control_session.hpp"
#include "robot_webrtc/control/nav2/nav_cancel_tracker.hpp"
#include "robot_webrtc/common/transport/signaling_client.hpp"
#include "robot_webrtc/common/metrics/latency_stats.hpp"
#include "robot_webrtc/control/node/telemetry_publisher.hpp"
#include "robot_webrtc/control/telemetry/telemetry.hpp"
#include "robot_webrtc/control/transport/webrtc_data_session.hpp"

namespace robot_webrtc::control
{
using common::LatencyStats;
using common::SignalingClient;
using common::SignalingMessage;

// The Data node's gate: one motion authority for the whole robot.
//
// It owns the only writer of /cmd_vel_selected (see
// .scratch/robot-webrtc/issues/12-control-arbitration.md), accepts Nav2
// commands from /cmd_vel_nav only while AUTO, and turns a browser's
// control/motion DataChannels into either motion intent or an explicit
// rejection.  /cmd_vel itself is never touched here: collision_monitor stays
// its single writer.
class ControlNode : public rclcpp::Node
{
public:
  explicit ControlNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~ControlNode() override;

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
  TelemetrySnapshot build_control_snapshot(int64_t now_ns) const;
  std::string state_descriptor(const ControlState & state) const;
  void on_telemetry_state_timer();
  void update_pose_and_map_tf();
  void send_telemetry_to_sessions();

  void on_nav_command(const geometry_msgs::msg::Twist & twist);
  void on_odom(const nav_msgs::msg::Odometry & odom);
  void on_diagnostics(const diagnostic_msgs::msg::DiagnosticArray & array);
  void on_battery(const sensor_msgs::msg::BatteryState & battery);
  void on_joints(const sensor_msgs::msg::JointState & joints);
  void on_global_map(const nav_msgs::msg::OccupancyGrid & grid);
  void on_local_map(const nav_msgs::msg::OccupancyGrid & grid);
  void on_nav_path(const nav_msgs::msg::Path & path);
  void on_nav_footprint(const geometry_msgs::msg::PolygonStamped & footprint);
  void on_goal_pose(const geometry_msgs::msg::PoseStamped & pose);
  void on_audio_state(const std_msgs::msg::String & state);

  int64_t monotonic_ns() const;
  int64_t wall_ns() const;
  void request_estop(const std::string & reason, int64_t now_ns);
  void publish_estop_state(bool engaged);

  // --- Nav2 cancellation gate (criterion ②) ----------------------------
  // Both action servers are cancelled and both status streams are watched, so
  // a goal that Nav2 has not finished retiring blocks the takeover.
  void create_nav_cancel_clients();
  void begin_nav_cancel(int64_t now_ns);
  void run_nav_cancel(int64_t now_ns);
  void record_cancel_response(
    uint64_t generation, NavCancelTracker::Action action, bool accepted,
    const std::vector<std::string> & goal_ids);
  void observe_nav_status(
    NavCancelTracker::Action action, const action_msgs::msg::GoalStatusArray & message);
  // Unconditional stop with no JS round trip: a dead Nav2 server is a safety
  // event, and the arbiter records the reason for telemetry.
  void fail_nav_cancel(const char * reason);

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
  // Telemetry DataChannel parameters (defaults are owned by TelemetryPublisherConfig).
  double telemetry_state_period_s_ = 0.1;
  double telemetry_health_period_s_ = 1.0;
  int64_t telemetry_max_bytes_ = 16 * 1024;
  int64_t telemetry_map_chunk_bytes_ = 32 * 1024;
  double telemetry_local_map_max_hz_ = 4.0;
  bool telemetry_board_health_enabled_ = true;
  std::string battery_topic_ = "/battery_state";
  std::string joint_states_topic_ = "/joint_states";
  std::string global_map_topic_ = "/map";
  std::string local_costmap_topic_ = "/local_costmap/costmap";
  std::string nav_path_topic_ = "/plan";
  std::string footprint_topic_ = "/local_costmap/published_footprint";
  std::string goal_pose_topic_ = "/goal_pose";
  std::string audio_state_topic_ = "/robot_webrtc/audio_state";
  ArbiterParams params_;

  ControlArbiter arbiter_;
  std::unique_ptr<ControlSessionManager> sessions_;
  std::unique_ptr<WebRtcDataSession> rtc_;
  std::unique_ptr<SignalingClient> signaling_;
  std::unique_ptr<TelemetryPublisher> telemetry_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr global_map_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr local_costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr nav_path_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr audio_state_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr selected_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr gimbal_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr steer_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr telemetry_pub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr telemetry_timer_;
  rclcpp::TimerBase::SharedPtr telemetry_state_timer_;

  // Nav2 action clients.  They are created only when the parameters do not
  // disable them, so a deployment without Nav2 (a bench) still starts.
  using Navigate = nav2_msgs::action::NavigateToPose;
  using NavigateThrough = nav2_msgs::action::NavigateThroughPoses;
  using NavigateGoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
  using NavigateThroughGoalHandle = rclcpp_action::ClientGoalHandle<NavigateThrough>;
  bool nav2_actions_enabled_ = true;
  std::string nav_to_pose_action_ = "navigate_to_pose";
  std::string nav_through_poses_action_ = "navigate_through_poses";
  rclcpp_action::Client<Navigate>::SharedPtr navigate_client_;
  rclcpp_action::Client<NavigateThrough>::SharedPtr navigate_through_client_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr navigate_status_sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr
    navigate_through_status_sub_;
  NavCancelTracker nav_cancel_tracker_;
  // Monotonic attempt counter: a response that arrives after the next takeover
  // began belongs to the previous attempt and is dropped.
  uint64_t nav_cancel_generation_ = 0;
  // Set while a cancel request is in flight; `run_nav_cancel` polls it and
  // turns "never answered" into the timeout SAFE_STOP.
  bool nav_cancel_in_flight_ = false;

  // Criterion ⑤, two windows both ending at the /cmd_vel_selected publish:
  // control_latency_ starts when the DataChannel callback stamped the frame,
  // arbiter_latency_ when this node's tick handed it to the arbiter.
  LatencyStats control_latency_;
  LatencyStats arbiter_latency_;
  // Earliest unmeasured frame since the last publish; 0 means none.
  int64_t pending_ctrl_arrival_ns_ = 0;
  int64_t pending_ctrl_handoff_ns_ = 0;

  int64_t last_chassis_publish_ns_ = 0;
  int64_t last_selected_publish_ns_ = 0;
  std::string last_published_telemetry_;
  bool estop_request_published_ = false;
  bool last_estop_published_ = false;
  bool local_estop_ = false;
  bool gateway_estop_latched_ = false;
  bool gateway_seen_ = false;
  int64_t last_gateway_estop_ns_ = 0;

  // Odom pose cached for the map-frame TF composition done on the telemetry
  // timer (the arbiter only needs twist; telemetry needs the full pose).
  bool have_odom_pose_ = false;
  double odom_pose_x_ = 0.0;
  double odom_pose_y_ = 0.0;
  double odom_pose_yaw_ = 0.0;
  std::string odom_child_frame_ = "base_footprint";

  struct TelemetrySessionState
  {
    bool state_sent = false;
    uint64_t global_sent = 0;
    uint64_t local_sent = 0;
  };
  std::map<std::string, TelemetrySessionState> telemetry_sessions_;
};
}  // namespace robot_webrtc::control
