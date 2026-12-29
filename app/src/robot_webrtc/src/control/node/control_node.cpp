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

#include "robot_webrtc/control/node/control_node.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include <action_msgs/msg/goal_status.hpp>
#include <action_msgs/srv/cancel_goal.hpp>

#include "robot_webrtc/common/metrics/latency_stats.hpp"
#include "robot_webrtc/common/time/clock.hpp"
#include "robot_webrtc/control/telemetry/telemetry.hpp"

namespace robot_webrtc::control
{
using common::IceServerEntry;
using common::IceServerSpec;
using common::SignalingConfig;
using common::SignalingMessage;
using common::SignalingRelay;
using common::SignalingWebSocketTransport;
using common::WebRtcConfig;
using common::realtime_now_ns;

namespace
{
constexpr const char * kEstopTopic = "/emergency_stop";
constexpr const char * kEstopDiagnosticName = "Emergency Stop";
constexpr int64_t kGatewayEstopStaleNs = 2'000'000'000;

bool split_urls(const std::string & value, std::vector<std::string> & out)
{
  out.clear();
  size_t start = 0;
  while (start <= value.size()) {
    const size_t comma = value.find(',', start);
    const size_t end = comma == std::string::npos ? value.size() : comma;
    std::string item = value.substr(start, end - start);
    while (!item.empty() && item.front() == ' ') {
      item.erase(item.begin());
    }
    while (!item.empty() && item.back() == ' ') {
      item.pop_back();
    }
    if (!item.empty()) {
      out.push_back(item);
    }
    if (comma == std::string::npos) {
      break;
    }
    start = comma + 1;
  }
  return !out.empty();
}
}  // namespace

ControlNode::ControlNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("robot_webrtc_data", options), arbiter_(params_)
{
  declare_parameters();
  load_parameters();
  arbiter_ = ControlArbiter(params_);

  telemetry_ = std::make_unique<TelemetryPublisher>(telemetry_config_);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  ControllerSessionConfig session_config;
  session_config.jwt_secret = jwt_secret_;
  session_config.robot_id = robot_id_;
  session_config.allow_unverified_sessions = allow_unverified_sessions_;
  // The takeover gate owns the cancel handshake; the manager only starts it.
  session_config.start_nav_cancel = [this](int64_t now_ns) {begin_nav_cancel(now_ns);};
  // Ticket 15 hooks.  They stay closures over `nav_goals_`, which the action
  // clients create a few lines below; nothing calls them before the node spins.
  session_config.nav_goal_busy = [this]() {
      return nav_goals_ != nullptr && nav_goals_->busy();
    };
  session_config.start_nav_goal =
    [this](const NavGoalRequestInfo & request, uint64_t token) {
      NavGoalOutcome outcome;
      outcome.waypoint_count = static_cast<int>(request.poses.size());
      if (!nav_goals_) {
        outcome.reason = "invalid_state";
        outcome.detail = "Nav2 goal dispatch is not available on this robot";
        return outcome;
      }
      return nav_goals_->dispatch(request, token, monotonic_ns());
    };
  session_config.cancel_nav_goal = [this]() {
      if (!nav_goals_) {
        NavCancelOutcome outcome;
        outcome.reason = "invalid_state";
        outcome.detail = "Nav2 goal cancellation is not available on this robot";
        return outcome;
      }
      return nav_goals_->cancel_now(monotonic_ns());
    };
  session_config.media_action_handler =
    [this](const std::string & action, const std::string & target, std::string & error) {
      if (!degradation_command_pub_) {
        error = "degradation command publisher unavailable";
        return false;
      }
      std_msgs::msg::String message;
      message.data = std::string("{\"action\":\"") + action +
        "\",\"service\":\"" + target + "\"}";
      degradation_command_pub_->publish(message);
      return true;
    };
  sessions_ = std::make_unique<ControlSessionManager>(
    arbiter_, session_config, [this]() {return wall_ns();});

  rtc_ = std::make_unique<WebRtcDataSession>(WebRtcConfig{});

  selected_pub_ = create_publisher<geometry_msgs::msg::Twist>(selected_command_topic_, 10);

  gimbal_pub_ = create_publisher<geometry_msgs::msg::Vector3>("/gimbal_cmd", 10);
  steer_pub_ = create_publisher<std_msgs::msg::Float32>("/steer_cmd", 10);
  estop_pub_ = create_publisher<std_msgs::msg::Bool>(kEstopTopic, 10);
  telemetry_pub_ = create_publisher<std_msgs::msg::String>(
    "/robot_webrtc/control_state", rclcpp::QoS(1).transient_local());
  degradation_command_pub_ = create_publisher<std_msgs::msg::String>(
    "/robot_webrtc/av/degradation_command", rclcpp::QoS(10));

  // Nav2's controller_server and behavior_server publish here (upstream
  // remap).  This node is the only consumer that forwards them, and only
  // during AUTO; robot_bringup's nav2_navigation_launch.py takes the velocity
  // smoother off this name and feeds it /cmd_vel_selected instead.
  nav_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    nav_command_topic_, 10,
    [this](const geometry_msgs::msg::Twist & twist) {on_nav_command(twist);});
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odom", 10,
    [this](const nav_msgs::msg::Odometry & odom) {on_odom(odom);});
  diagnostics_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10,
    [this](const diagnostic_msgs::msg::DiagnosticArray & array) {on_diagnostics(array);});
  if (!telemetry_config_.battery_topic.empty()) {
    battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      telemetry_config_.battery_topic, 10,
      [this](const sensor_msgs::msg::BatteryState & battery) {on_battery(battery);});
  }
  if (!telemetry_config_.joint_states_topic.empty()) {
    joint_states_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      telemetry_config_.joint_states_topic, 10,
      [this](const sensor_msgs::msg::JointState & joints) {on_joints(joints);});
  }
  if (!telemetry_config_.global_map_topic.empty()) {
    global_map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      telemetry_config_.global_map_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](const nav_msgs::msg::OccupancyGrid & grid) {on_global_map(grid);});
  }
  if (!telemetry_config_.local_costmap_topic.empty()) {
    local_costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      telemetry_config_.local_costmap_topic, rclcpp::QoS(10).reliable(),
      [this](const nav_msgs::msg::OccupancyGrid & grid) {on_local_map(grid);});
  }
  if (!telemetry_config_.nav_path_topic.empty()) {
    nav_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      telemetry_config_.nav_path_topic, 10,
      [this](const nav_msgs::msg::Path & path) {on_nav_path(path);});
  }
  if (!telemetry_config_.footprint_topic.empty()) {
    footprint_sub_ = create_subscription<geometry_msgs::msg::PolygonStamped>(
      telemetry_config_.footprint_topic, 10,
      [this](const geometry_msgs::msg::PolygonStamped & footprint) {
        on_nav_footprint(footprint);
      });
  }
  if (!telemetry_config_.goal_pose_topic.empty()) {
    goal_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      telemetry_config_.goal_pose_topic, 10,
      [this](const geometry_msgs::msg::PoseStamped & pose) {on_goal_pose(pose);});
  }
  if (!telemetry_config_.audio_state_topic.empty()) {
    audio_state_sub_ = create_subscription<std_msgs::msg::String>(
      telemetry_config_.audio_state_topic, 10,
      [this](const std_msgs::msg::String & state) {on_audio_state(state);});
  }

  tick_timer_ = create_wall_timer(
    std::chrono::microseconds(static_cast<int64_t>(tick_period_s_ * 1e6)),
    [this]() {on_tick();});
  telemetry_timer_ = create_wall_timer(
    std::chrono::microseconds(static_cast<int64_t>(telemetry_period_s_ * 1e6)),
    [this]() {publish_telemetry(monotonic_ns());});
  telemetry_state_timer_ = create_wall_timer(
    std::chrono::microseconds(static_cast<int64_t>(telemetry_config_.state_period_ns / 1000)),
    [this]() {on_telemetry_state_timer();});

  if (jwt_secret_.empty()) {
    if (allow_unverified_sessions_) {
      RCLCPP_WARN(
        get_logger(),
        "jwt_secret is not configured: control sessions are accepted unverified "
        "(development only, role is assumed operator)");
    } else {
      RCLCPP_ERROR(
        get_logger(),
        "jwt_secret is not configured: every control session will be rejected");
    }
  }
  create_nav_cancel_clients();

  // The robot boots armed for autonomy: Nav2 and the browser both have to work
  // on an unattended robot.  Arming never survives safety events: an E-stop
  // latches and disarms, and the operator must release the latch and re-arm
  // before anything may move again.
  arbiter_.set_motion_armed(true, monotonic_ns());
  open_signaling();
}

ControlNode::~ControlNode()
{
  close_signaling();
  if (rtc_) {
    rtc_->close_all();
  }
}

int64_t ControlNode::monotonic_ns() const
{
  return common::monotonic_now_ns();
}

int64_t ControlNode::wall_ns() const
{
  return realtime_now_ns();
}

void ControlNode::declare_parameters()
{
  declare_parameter<std::string>("robot_id", robot_id_);
  declare_parameter<std::string>("nav_command_topic", nav_command_topic_);
  declare_parameter<std::string>("selected_command_topic", selected_command_topic_);
  declare_parameter<std::string>("signaling_url", std::string());
  declare_parameter<std::string>("signaling_device_id", std::string());
  declare_parameter<std::string>("signaling_secret", std::string());
  declare_parameter<std::string>("jwt_secret", std::string());
  declare_parameter<bool>("allow_unverified_sessions", false);
  declare_parameter<std::string>("ice_servers", std::string());
  declare_parameter<bool>("streaming", true);
  declare_parameter<double>("tick_period_s", tick_period_s_);
  declare_parameter<double>("telemetry_period_s", telemetry_period_s_);
  declare_parameter<double>("chassis_publish_period_s", chassis_period_s_);
  declare_parameter<double>("max_linear_mps", params_.limits.max_linear_mps);
  declare_parameter<double>("max_angular_rps", params_.limits.max_angular_rps);
  declare_parameter<double>("max_steer_rad", params_.limits.max_steer_rad);
  declare_parameter<double>("wheelbase_m", params_.limits.wheelbase_m);
  declare_parameter<double>("gimbal_pan_limit_deg", params_.limits.gimbal_pan_limit_deg);
  declare_parameter<double>("gimbal_tilt_limit_deg", params_.limits.gimbal_tilt_limit_deg);
  declare_parameter<double>("lease_ms", params_.lease_ns / 1'000'000.0);
  declare_parameter<double>(
    "nav_command_timeout_ms",
    params_.nav_command_timeout_ns / 1'000'000.0);
  declare_parameter<double>(
    "nav_cancel_timeout_s",
    params_.nav_cancel_timeout_ns / 1'000'000'000.0);
  declare_parameter<double>("stop_linear_mps", params_.stop_linear_mps);
  declare_parameter<double>("stop_angular_rps", params_.stop_angular_rps);
  // Nav2 is reached through its action servers; a bench image without Nav2
  // turns the gate off instead of failing every takeover.
  declare_parameter<bool>("nav2_actions_enabled", nav2_actions_enabled_);
  declare_parameter<std::string>("nav_to_pose_action", nav_to_pose_action_);
  declare_parameter<std::string>("nav_through_poses_action", nav_through_poses_action_);
  const NavGoalServiceConfig nav_goal_defaults;
  declare_parameter<std::string>("nav_goal_frame_id", nav_goal_defaults.frame_id);
  declare_parameter<double>(
    "nav_goal_response_timeout_s", nav_goal_defaults.action_response_timeout_s);
  declare_parameter<double>(
    "nav_goal_retire_repeat_s", nav_goal_defaults.retire_repeat_s);
  declare_parameter<double>(
    "nav_goal_pending_grace_s", nav_goal_defaults.pending_grace_s);
  // Telemetry DataChannel (ticket 14): defaults live in TelemetryPublisherConfig;
  // the compatibility YAML does not repeat them.
  const TelemetryPublisherConfig telemetry_defaults;
  declare_parameter<double>(
    "telemetry_state_period_s",
    static_cast<double>(telemetry_defaults.state_period_ns) / 1e9);
  declare_parameter<double>(
    "telemetry_health_period_s",
    static_cast<double>(telemetry_defaults.health_period_ns) / 1e9);
  declare_parameter<int64_t>(
    "telemetry_max_bytes", static_cast<int64_t>(telemetry_defaults.max_state_bytes));
  declare_parameter<int64_t>(
    "telemetry_map_chunk_bytes", static_cast<int64_t>(telemetry_defaults.map_chunk_bytes));
  declare_parameter<double>(
    "telemetry_local_map_max_hz", telemetry_defaults.local_map_max_hz);
  declare_parameter<double>(
    "telemetry_wheel_track_width_m", telemetry_defaults.wheel_track_width_m);
  declare_parameter<bool>(
    "telemetry_board_health_enabled", telemetry_defaults.board_health_enabled);
  declare_parameter<std::string>("telemetry_battery_topic", telemetry_config_.battery_topic);
  declare_parameter<std::string>(
    "telemetry_joint_states_topic", telemetry_config_.joint_states_topic);
  declare_parameter<std::string>(
    "telemetry_global_map_topic", telemetry_config_.global_map_topic);
  declare_parameter<std::string>(
    "telemetry_local_costmap_topic", telemetry_config_.local_costmap_topic);
  declare_parameter<std::string>("telemetry_nav_path_topic", telemetry_config_.nav_path_topic);
  declare_parameter<std::string>(
    "telemetry_footprint_topic", telemetry_config_.footprint_topic);
  declare_parameter<std::string>("telemetry_goal_pose_topic", telemetry_config_.goal_pose_topic);
  declare_parameter<std::string>(
    "telemetry_audio_state_topic", telemetry_config_.audio_state_topic);
}

void ControlNode::load_parameters()
{
  get_parameter("robot_id", robot_id_);
  get_parameter("nav_command_topic", nav_command_topic_);
  get_parameter("selected_command_topic", selected_command_topic_);
  get_parameter("signaling_url", signaling_url_);
  get_parameter("signaling_device_id", signaling_device_id_);
  get_parameter("signaling_secret", signaling_secret_);
  get_parameter("jwt_secret", jwt_secret_);
  get_parameter("allow_unverified_sessions", allow_unverified_sessions_);
  get_parameter("streaming", streaming_);
  std::string ice;
  get_parameter("ice_servers", ice);
  split_urls(ice, ice_servers_);
  get_parameter("tick_period_s", tick_period_s_);
  get_parameter("telemetry_period_s", telemetry_period_s_);
  get_parameter("chassis_publish_period_s", chassis_period_s_);
  get_parameter("max_linear_mps", params_.limits.max_linear_mps);
  get_parameter("max_angular_rps", params_.limits.max_angular_rps);
  get_parameter("max_steer_rad", params_.limits.max_steer_rad);
  get_parameter("wheelbase_m", params_.limits.wheelbase_m);
  get_parameter("gimbal_pan_limit_deg", params_.limits.gimbal_pan_limit_deg);
  get_parameter("gimbal_tilt_limit_deg", params_.limits.gimbal_tilt_limit_deg);
  double lease_ms = params_.lease_ns / 1'000'000.0;
  double nav_ms = params_.nav_command_timeout_ns / 1'000'000.0;
  double cancel_s = params_.nav_cancel_timeout_ns / 1'000'000'000.0;
  get_parameter("lease_ms", lease_ms);
  get_parameter("nav_command_timeout_ms", nav_ms);
  get_parameter("nav_cancel_timeout_s", cancel_s);
  get_parameter("stop_linear_mps", params_.stop_linear_mps);
  get_parameter("stop_angular_rps", params_.stop_angular_rps);
  get_parameter("nav2_actions_enabled", nav2_actions_enabled_);
  get_parameter("nav_to_pose_action", nav_to_pose_action_);
  get_parameter("nav_through_poses_action", nav_through_poses_action_);
  get_parameter("nav_goal_frame_id", nav_goal_frame_id_);
  get_parameter("nav_goal_response_timeout_s", nav_goal_response_timeout_s_);
  get_parameter("nav_goal_retire_repeat_s", nav_goal_retire_repeat_s_);
  get_parameter("nav_goal_pending_grace_s", nav_goal_pending_grace_s_);
  const TelemetryPublisherConfig telemetry_defaults;
  double telemetry_state_period_s =
    static_cast<double>(telemetry_defaults.state_period_ns) / 1e9;
  double telemetry_health_period_s =
    static_cast<double>(telemetry_defaults.health_period_ns) / 1e9;
  int64_t telemetry_max_bytes = static_cast<int64_t>(telemetry_defaults.max_state_bytes);
  int64_t telemetry_map_chunk_bytes =
    static_cast<int64_t>(telemetry_defaults.map_chunk_bytes);
  double telemetry_local_map_max_hz = telemetry_defaults.local_map_max_hz;
  bool telemetry_board_health_enabled = telemetry_defaults.board_health_enabled;
  get_parameter("telemetry_state_period_s", telemetry_state_period_s);
  get_parameter("telemetry_health_period_s", telemetry_health_period_s);
  get_parameter("telemetry_max_bytes", telemetry_max_bytes);
  get_parameter("telemetry_map_chunk_bytes", telemetry_map_chunk_bytes);
  get_parameter("telemetry_local_map_max_hz", telemetry_local_map_max_hz);
  double telemetry_wheel_track_width_m = telemetry_defaults.wheel_track_width_m;
  get_parameter("telemetry_wheel_track_width_m", telemetry_wheel_track_width_m);
  get_parameter("telemetry_board_health_enabled", telemetry_board_health_enabled);
  get_parameter("telemetry_battery_topic", telemetry_config_.battery_topic);
  get_parameter("telemetry_joint_states_topic", telemetry_config_.joint_states_topic);
  get_parameter("telemetry_global_map_topic", telemetry_config_.global_map_topic);
  get_parameter("telemetry_local_costmap_topic", telemetry_config_.local_costmap_topic);
  get_parameter("telemetry_nav_path_topic", telemetry_config_.nav_path_topic);
  get_parameter("telemetry_footprint_topic", telemetry_config_.footprint_topic);
  get_parameter("telemetry_goal_pose_topic", telemetry_config_.goal_pose_topic);
  get_parameter("telemetry_audio_state_topic", telemetry_config_.audio_state_topic);
  if (telemetry_state_period_s <= 0.0) {
    RCLCPP_WARN(
      get_logger(), "telemetry_state_period_s=%.3f is not positive; using %.3f",
      telemetry_state_period_s,
      static_cast<double>(telemetry_defaults.state_period_ns) / 1e9);
    telemetry_state_period_s =
      static_cast<double>(telemetry_defaults.state_period_ns) / 1e9;
  }
  if (telemetry_health_period_s <= 0.0) {
    RCLCPP_WARN(
      get_logger(), "telemetry_health_period_s=%.3f is not positive; using %.3f",
      telemetry_health_period_s,
      static_cast<double>(telemetry_defaults.health_period_ns) / 1e9);
    telemetry_health_period_s =
      static_cast<double>(telemetry_defaults.health_period_ns) / 1e9;
  }
  if (telemetry_max_bytes < 512 ||
    telemetry_max_bytes > static_cast<int64_t>(kTelemetryStateMaxBytes))
  {
    RCLCPP_WARN(
      get_logger(), "telemetry_max_bytes=%s outside [512, %zu]; clamping",
      std::to_string(telemetry_max_bytes).c_str(), kTelemetryStateMaxBytes);
    telemetry_max_bytes = std::clamp<int64_t>(
      telemetry_max_bytes, 512, static_cast<int64_t>(kTelemetryStateMaxBytes));
  }
  if (telemetry_map_chunk_bytes < 1024 ||
    telemetry_map_chunk_bytes > static_cast<int64_t>(kMapChunkMaxBytes))
  {
    RCLCPP_WARN(
      get_logger(), "telemetry_map_chunk_bytes=%s outside [1024, %zu]; clamping",
      std::to_string(telemetry_map_chunk_bytes).c_str(), kMapChunkMaxBytes);
    telemetry_map_chunk_bytes = std::clamp<int64_t>(
      telemetry_map_chunk_bytes, 1024, static_cast<int64_t>(kMapChunkMaxBytes));
  }
  if (telemetry_local_map_max_hz < 2.0 || telemetry_local_map_max_hz > 5.0) {
    RCLCPP_WARN(
      get_logger(), "telemetry_local_map_max_hz=%.3f outside [2, 5]; using %.3f",
      telemetry_local_map_max_hz, telemetry_defaults.local_map_max_hz);
    telemetry_local_map_max_hz = telemetry_defaults.local_map_max_hz;
  }
  telemetry_config_.state_period_ns =
    static_cast<int64_t>(telemetry_state_period_s * 1e9);
  telemetry_config_.health_period_ns =
    static_cast<int64_t>(telemetry_health_period_s * 1e9);
  telemetry_config_.max_state_bytes = static_cast<size_t>(telemetry_max_bytes);
  telemetry_config_.map_chunk_bytes = static_cast<size_t>(telemetry_map_chunk_bytes);
  telemetry_config_.local_map_max_hz = telemetry_local_map_max_hz;
  telemetry_config_.board_health_enabled = telemetry_board_health_enabled;
  if (!std::isfinite(telemetry_wheel_track_width_m) ||
    telemetry_wheel_track_width_m <= 0.0 || telemetry_wheel_track_width_m > 5.0)
  {
    RCLCPP_WARN(
      get_logger(), "telemetry_wheel_track_width_m=%.3f is invalid; using %.3f",
      telemetry_wheel_track_width_m, telemetry_defaults.wheel_track_width_m);
    telemetry_wheel_track_width_m = telemetry_defaults.wheel_track_width_m;
  }
  telemetry_config_.wheel_track_width_m = telemetry_wheel_track_width_m;
  params_.lease_ns = static_cast<int64_t>(lease_ms * 1e6);
  params_.nav_command_timeout_ns = static_cast<int64_t>(nav_ms * 1e6);
  params_.nav_cancel_timeout_ns = static_cast<int64_t>(cancel_s * 1e9);
  if (tick_period_s_ <= 0.0) {
    tick_period_s_ = 0.02;
  }
  if (telemetry_period_s_ <= 0.0) {
    telemetry_period_s_ = 0.2;
  }
  if (chassis_period_s_ <= 0.0) {
    chassis_period_s_ = 0.05;
  }
}

bool ControlNode::streaming_enabled() const
{
  // The AV node is the endpoint that pairs with the hub in a real deployment;
  // when both are on the same robot only one of them may open the "data" leg.
  return streaming_;
}

void ControlNode::open_signaling()
{
  if (!streaming_enabled()) {
    RCLCPP_INFO(
      get_logger(),
      "streaming disabled: control plane runs locally, no browser transport");
    return;
  }
  if (signaling_url_.empty()) {
    RCLCPP_INFO(
      get_logger(),
      "signaling_url not set: the control plane starts without a browser transport");
    return;
  }
  if (signaling_device_id_.empty() || signaling_secret_.empty()) {
    RCLCPP_ERROR(
      get_logger(),
      "signaling_device_id/signaling_secret missing: refusing to pair with the hub");
    return;
  }
  SignalingConfig config;
  config.url = signaling_url_;
  config.device_id = signaling_device_id_;
  config.secret = signaling_secret_;
  config.endpoint = "data";
  config.robot_id = robot_id_;
  auto transport = std::make_unique<SignalingWebSocketTransport>(signaling_url_);
  transport->set_message_handler(
    [this](const std::string & payload) {
      if (signaling_) {
        signaling_->on_transport_message(payload);
      }
    });
  transport->set_closed_handler(
    [this]() {
      if (signaling_) {
        signaling_->on_transport_closed();
      }
    });
  signaling_ = std::make_unique<SignalingClient>(
    config, std::move(transport), [this]() {return monotonic_ns();});

  signaling_->set_offer_handler(
    [this](const SignalingMessage & message) {
      return on_offer(message);
    });
  signaling_->set_answer_handler(
    [this](const SignalingMessage & message) {
      on_signaling_reply(message);
    });
  signaling_->set_connection_handler(
    [this](bool connected) {
      if (!connected) {
        RCLCPP_WARN(get_logger(), "signaling connection lost");
      } else {
        RCLCPP_INFO(get_logger(), "signaling connected");
        // The hub sends ICE servers only after the device is authenticated.
        std::vector<IceServerEntry> entries;
        for (const IceServerSpec & spec : signaling_->ice_servers()) {
          for (const std::string & url : spec.urls) {
            IceServerEntry entry;
            entry.uri = url;
            entry.username = spec.username;
            entry.password = spec.password;
            entries.push_back(std::move(entry));
          }
        }
        if (!entries.empty()) {
          rtc_ = std::make_unique<WebRtcDataSession>(WebRtcConfig{std::move(entries)});
        }
      }
    });
  signaling_->set_closed_handler(
    [this](const SignalingMessage & message) {
      if (message.session_id.empty()) {
        return;
      }
      RCLCPP_INFO(get_logger(), "signalling ended session %s", message.session_id.c_str());
      drop_data_session(message.session_id, monotonic_ns());
    });
  if (!signaling_->connect()) {
    RCLCPP_ERROR(
      get_logger(), "failed to open the signaling socket to %s",
      signaling_url_.c_str());
  }
}

void ControlNode::close_signaling()
{
  if (signaling_) {
    signaling_->disconnect();
    signaling_.reset();
  }
}

bool ControlNode::on_offer(const SignalingMessage & message)
{
  if (message.session_id.empty() || message.sdp.empty()) {
    RCLCPP_WARN(get_logger(), "ignoring offer without session_id or sdp");
    return false;
  }
  RCLCPP_INFO(
    get_logger(), "browser session %s offered a DataChannel (role %s)",
    message.session_id.c_str(), message.role.c_str());
  // A fresh offer is a reconnect: force the next tick to send a complete state
  // and map snapshot again instead of assuming the browser kept its cache.
  if (telemetry_) {
    telemetry_->reset_session(message.session_id);
  }
  rtc_->prepare_for_offer(message.session_id);
  rtc_->apply_offer(message.session_id, message.sdp);
  return true;
}

void ControlNode::on_signaling_reply(const SignalingMessage & message)
{
  if (message.session_id.empty()) {
    return;
  }
  if (message.type == "candidate" || !message.candidate.empty()) {
    rtc_->apply_candidate(message.session_id, message.candidate, message.mid);
  }
}

void ControlNode::register_data_session(const std::string & session_id)
{
  sessions_->register_session(
    session_id, [this](
      const SessionId & id, const std::string & payload) {
      if (!rtc_->send_control(id, payload)) {
        RCLCPP_WARN(get_logger(), "control reply to %s was not delivered", id.c_str());
      }
    });
}

void ControlNode::drop_data_session(const std::string & session_id, int64_t now_ns)
{
  if (telemetry_) {
    telemetry_->reset_session(session_id);
  }
  sessions_->on_connection_closed(session_id, now_ns);
  rtc_->close_session(session_id);
}

void ControlNode::create_nav_cancel_clients()
{
  if (!nav2_actions_enabled_) {
    RCLCPP_INFO(
      get_logger(),
      "nav2_actions_enabled is false: every takeover skips the Nav2 cancel gate");
    return;
  }
  // The status streams are latched: a goal that went terminal before this
  // subscription existed still has to be seen, and a stale EXECUTING entry
  // would block the gate forever.
  const auto status_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  navigate_client_ = rclcpp_action::create_client<Navigate>(this, nav_to_pose_action_);
  navigate_through_client_ =
    rclcpp_action::create_client<NavigateThrough>(this, nav_through_poses_action_);
  navigate_status_sub_ = create_subscription<action_msgs::msg::GoalStatusArray>(
    nav_to_pose_action_ + "/_action/status", status_qos,
    [this](action_msgs::msg::GoalStatusArray::ConstSharedPtr message) {
      observe_nav_status(NavCancelTracker::Action::kNavigateToPose, *message);
    });
  navigate_through_status_sub_ = create_subscription<action_msgs::msg::GoalStatusArray>(
    nav_through_poses_action_ + "/_action/status", status_qos,
    [this](action_msgs::msg::GoalStatusArray::ConstSharedPtr message) {
      observe_nav_status(NavCancelTracker::Action::kNavigateThroughPoses, *message);
    });
  create_nav_goal_service();
}

void ControlNode::create_nav_goal_service()
{
  NavGoalServiceConfig config;
  config.frame_id = nav_goal_frame_id_;
  config.action_response_timeout_s = nav_goal_response_timeout_s_;
  config.retire_repeat_s = nav_goal_retire_repeat_s_;
  config.pending_grace_s = nav_goal_pending_grace_s_;
  nav_goals_ = std::make_unique<NavGoalService>(
    *this, config, navigate_client_, navigate_through_client_);
  // The paired `nav_goal_result` leaves through the session manager, so it is
  // delivered to the browser that asked and nowhere else.
  nav_goals_->set_hooks(
    [this](uint64_t token, const NavGoalOutcome & outcome) {
      if (sessions_) {
        sessions_->complete_nav_goal(token, outcome);
      }
    },
    [this](
      const std::vector<TelemetryPoint> & waypoints, const std::string & goal_id) {
      if (telemetry_) {
        telemetry_->set_nav_goal(waypoints, "web", goal_id);
      }
    },
    [this](int waypoint_index) {
      if (telemetry_) {
        telemetry_->set_nav_current_index(waypoint_index);
      }
    });
  RCLCPP_INFO(
    get_logger(),
    "Nav2 goal dispatch enabled: frame %s, action response deadline %.1f s",
    nav_goal_frame_id_.c_str(), nav_goal_response_timeout_s_);
}

void ControlNode::on_nav_goal_tick(int64_t now_ns)
{
  if (!nav_goals_) {
    return;
  }
  nav_goals_->tick(now_ns, arbiter_.state());
  if (telemetry_ && nav_goals_->nav_state() != last_nav_goal_state_) {
    last_nav_goal_state_ = nav_goals_->nav_state();
    telemetry_->set_nav_state(last_nav_goal_state_);
  }
}

void ControlNode::begin_nav_cancel(int64_t now_ns)
{
  (void)now_ns;
  nav_cancel_generation_ += 1;
  nav_cancel_tracker_.begin();
  // The arbiter only opens the gate once both answers are in and every goal
  // they listed has gone terminal; until then the takeover waits.
  nav_cancel_in_flight_ = true;
  if (!navigate_client_ || !navigate_through_client_) {
    // Nav2 is not on this robot: there is no goal to cancel, so the gate
    // passes immediately instead of timing out on a server that never was.
    nav_cancel_in_flight_ = false;
    nav_cancel_tracker_.record_response(NavCancelTracker::Action::kNavigateToPose, true, {});
    nav_cancel_tracker_.record_response(
      NavCancelTracker::Action::kNavigateThroughPoses, true, {});
    sessions_->arbiter().nav_cancel_progress(NavCancelResult::kConfirmed);
    return;
  }
  // Both actions answer with the same CancelGoal service, so one decoder serves
  // both; the action tag says which status stream the answer belongs to.
  const uint64_t generation = nav_cancel_generation_;
  const auto on_response =
    [this, generation](
    NavCancelTracker::Action action,
    action_msgs::srv::CancelGoal::Response::SharedPtr response) {
      const bool acknowledged = response != nullptr &&
        response->return_code == action_msgs::srv::CancelGoal::Response::ERROR_NONE;
      std::vector<std::string> goal_ids;
      if (acknowledged) {
        for (const auto & goal : response->goals_canceling) {
          goal_ids.emplace_back(goal.goal_id.uuid.begin(), goal.goal_id.uuid.end());
        }
      }
      record_cancel_response(generation, action, acknowledged, goal_ids);
    };
  try {
    navigate_client_->async_cancel_all_goals(
      [on_response](action_msgs::srv::CancelGoal::Response::SharedPtr response) {
        on_response(NavCancelTracker::Action::kNavigateToPose, response);
      });
    navigate_through_client_->async_cancel_all_goals(
      [on_response](action_msgs::srv::CancelGoal::Response::SharedPtr response) {
        on_response(NavCancelTracker::Action::kNavigateThroughPoses, response);
      });
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "Nav2 goal cancellation request failed: %s", error.what());
    fail_nav_cancel("nav2_cancel_failed");
  }
}

void ControlNode::record_cancel_response(
  uint64_t generation, NavCancelTracker::Action action, bool accepted,
  const std::vector<std::string> & goal_ids)
{
  if (generation != nav_cancel_generation_) {
    // A response from a takeover that has already been abandoned.
    return;
  }
  nav_cancel_tracker_.record_response(action, accepted, goal_ids);
  run_nav_cancel(monotonic_ns());
}

void ControlNode::observe_nav_status(
  NavCancelTracker::Action action, const action_msgs::msg::GoalStatusArray & message)
{
  if (telemetry_) {
    telemetry_->update_nav_status(message);
  }
  if (nav_goals_) {
    nav_goals_->observe_status(action, message);
  }
  if (!nav_cancel_tracker_.active()) {
    return;
  }
  for (const auto & status : message.status_list) {
    const bool terminal = status.status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED ||
      status.status == action_msgs::msg::GoalStatus::STATUS_CANCELED ||
      status.status == action_msgs::msg::GoalStatus::STATUS_ABORTED;
    nav_cancel_tracker_.observe_status(
      action,
      std::string(status.goal_info.goal_id.uuid.begin(), status.goal_info.goal_id.uuid.end()),
      terminal);
  }
  run_nav_cancel(monotonic_ns());
}

void ControlNode::run_nav_cancel(int64_t now_ns)
{
  if (!nav_cancel_in_flight_) {
    return;
  }
  if (nav_cancel_tracker_.refused()) {
    nav_cancel_in_flight_ = false;
    fail_nav_cancel("nav2_cancel_failed");
    return;
  }
  if (nav_cancel_tracker_.ready()) {
    nav_cancel_in_flight_ = false;
    sessions_->arbiter().nav_cancel_progress(NavCancelResult::kConfirmed);
    return;
  }
  // The arbiter owns the deadline: this only reports that the servers have not
  // answered yet, and the arbiter turns that into SAFE_STOP when it expires.
  (void)now_ns;
}

void ControlNode::fail_nav_cancel(const char * reason)
{
  nav_cancel_in_flight_ = false;
  RCLCPP_ERROR(
    get_logger(), "Nav2 goal cancellation failed (%s): entering SAFE_STOP",
    reason == nullptr ? "unknown" : reason);
  sessions_->arbiter().nav_cancel_progress(NavCancelResult::kFailed);
}

void ControlNode::on_tick()
{
  const int64_t now_ns = monotonic_ns();
  if (signaling_) {
    signaling_->poll(now_ns);
  }
  // Peer connections that failed or whose control channel closed: treat them
  // as deadman releases and clear their telemetry snapshot bookkeeping so a
  // reconnect starts from a full snapshot.
  std::vector<std::string> closed_sessions;
  rtc_->take_closed_sessions(closed_sessions);
  for (const std::string & closed_id : closed_sessions) {
    if (sessions_->has_session(closed_id)) {
      drop_data_session(closed_id, now_ns);
    }
  }

  // 1. Drain everything that arrived since the last tick.  Nothing below this
  //    block runs on a libdatachannel thread, so arbiter state has one owner.
  WebRtcDataSession::RelayMessage relay;
  while (rtc_->poll_relay(relay)) {
    if (!signaling_) {
      continue;
    }
    SignalingRelay out;
    out.session_id = relay.session_id;
    out.sdp = relay.sdp;
    out.candidate = relay.candidate;
    out.mid = relay.mid;
    signaling_->send_relay(relay.type, out);
  }
  WebRtcDataSession::Message message;
  while (rtc_->poll_message(message)) {
    if (!sessions_->has_session(message.session_id)) {
      if (!rtc_->session_open(message.session_id)) {
        continue;
      }
      register_data_session(message.session_id);
    }
    if (message.channel == "control") {
      const std::string payload(message.data.begin(), message.data.end());
      sessions_->handle_control_message(message.session_id, payload);
      continue;
    }
    if (message.channel != "motion") {
      continue;
    }
    // Motion frames are timed on arrival: the lease must not be refreshed by
    // a frame that sat in the queue.  The accepted frame is also the start of
    // both latency windows (criterion ⑤), measured down to the selected twist
    // this tick publishes: DataChannel arrival → publish, and arbiter handoff
    // → publish.  A batch drained in one tick is timed from its first frame,
    // which is the worst case the operator sees.  The handoff is stamped with
    // its own clock read: the tick's `now_ns` was taken before the queue was
    // drained, so reusing it would report the queue wait instead of the work.
    const int64_t handoff_ns = monotonic_ns();
    if (sessions_->handle_motion_frame(
        message.session_id, message.data.data(), message.data.size(), now_ns))
    {
      if (message.received_ns != 0 &&
        (pending_ctrl_arrival_ns_ == 0 || message.received_ns < pending_ctrl_arrival_ns_))
      {
        pending_ctrl_arrival_ns_ = message.received_ns;
      }
      if (pending_ctrl_handoff_ns_ == 0) {
        pending_ctrl_handoff_ns_ = handoff_ns;
      }
    }
  }

  // 2. Apply the E-stop sources that arrive outside the control plane.
  if (gateway_seen_ && gateway_estop_latched_ &&
    now_ns - last_gateway_estop_ns_ < kGatewayEstopStaleNs && !local_estop_)
  {
    request_estop("gateway_estop", now_ns);
  }

  // 3. Advance the state machine, then publish what it allows.
  sessions_->tick(now_ns);
  // The goal gate reads the authority the tick above just settled: a goal that
  // appeared while Nav2 does not hold it is retired here.
  on_nav_goal_tick(now_ns);
  publish_selected(now_ns);
  publish_auxiliary(now_ns);
  publish_startup_zero(now_ns);
}

void ControlNode::publish_startup_zero(int64_t now_ns)
{
  // A smoother that has never received a command has no active timer, so it
  // publishes nothing at all: the nodes downstream would then come up with no
  // command stream to slow down or to stop. One zero starts its clock, which
  // also lets the smoother's idle timeout zero the command stream on its own
  // whenever the arbiter stops publishing.
  if (now_ns - last_selected_publish_ns_ < static_cast<int64_t>(1e8)) {
    return;
  }
  geometry_msgs::msg::Twist message;
  selected_pub_->publish(message);
}


void ControlNode::publish_selected(int64_t now_ns)
{
  const Twist2d twist = arbiter_.selected_twist(now_ns);
  geometry_msgs::msg::Twist message;
  message.linear.x = twist.linear;
  message.angular.z = twist.angular;
  selected_pub_->publish(message);
  last_selected_publish_ns_ = now_ns;

  // ⑤: both windows close at the publish above, for a motion frame the arbiter
  // accepted this tick.  The closing read is taken here rather than reusing
  // `now_ns`: only then does the arbiter window measure the handoff → publish
  // work instead of the zero microseconds between two uses of one timestamp.
  // Nav2 commands never open either window, so the sample stays about the
  // browser path.
  if (pending_ctrl_arrival_ns_ != 0) {
    const int64_t published_ns = monotonic_ns();
    control_latency_.add(static_cast<double>(published_ns - pending_ctrl_arrival_ns_) / 1e6);
    if (pending_ctrl_handoff_ns_ != 0 && pending_ctrl_handoff_ns_ <= published_ns) {
      arbiter_latency_.add(static_cast<double>(published_ns - pending_ctrl_handoff_ns_) / 1e6);
    }
    pending_ctrl_arrival_ns_ = 0;
    pending_ctrl_handoff_ns_ = 0;
  }
}


void ControlNode::publish_auxiliary(int64_t now_ns)
{
  // The gateway needs a steady keep-alive on both auxiliary channels: a single
  // burst of commands would expire its own timeouts.
  if (now_ns - last_chassis_publish_ns_ < static_cast<int64_t>(chassis_period_s_ * 1e9)) {
    return;
  }
  last_chassis_publish_ns_ = now_ns;
  if (arbiter_.steer_cmd_active()) {
    // Steering is only accepted by the gateway while the E-stop is latched;
    // it lets the operator steer a pushed robot instead of driving it.
    std_msgs::msg::Float32 steer;
    steer.data = static_cast<float>(arbiter_.state().intent.steering *
      arbiter_.params().limits.max_steer_rad * 180.0 / 3.14159265358979323846);
    steer_pub_->publish(steer);
  }
  if (arbiter_.gimbal_enabled()) {
    const ControlLimits & limits = arbiter_.params().limits;
    geometry_msgs::msg::Vector3 gimbal;
    gimbal.x = arbiter_.state().intent.gimbal_pan * limits.gimbal_pan_limit_deg;
    gimbal.y = arbiter_.state().intent.gimbal_tilt * limits.gimbal_tilt_limit_deg;
    gimbal.z = 1.0;
    gimbal_pub_->publish(gimbal);
  }
  publish_estop_state(arbiter_.state().estop.latched);
}

void ControlNode::publish_estop_state(bool engaged)
{
  if (estop_request_published_ && engaged == last_estop_published_) {
    return;
  }
  estop_request_published_ = true;
  last_estop_published_ = engaged;
  std_msgs::msg::Bool message;
  message.data = engaged;
  estop_pub_->publish(message);
}

void ControlNode::request_estop(const std::string & reason, int64_t now_ns)
{
  arbiter_.request_estop(now_ns, reason);
  local_estop_ = true;
  publish_estop_state(true);
  RCLCPP_WARN(get_logger(), "E-stop latched: %s", reason.c_str());
}

void ControlNode::on_nav_command(const geometry_msgs::msg::Twist & twist)
{
  Twist2d command;
  command.linear = twist.linear.x;
  command.angular = twist.angular.z;
  // Rejected (and remembered as last_reject_reason) whenever Nav2 has no
  // authority: SAFE_STOP, REMOTE or a takeover in progress.  The command is
  // remembered regardless, so a takeover can tell "Nav2 still driving" from
  // "Nav2 idle" while its own gate is closed.
  arbiter_.nav_command(command, monotonic_ns());
}

void ControlNode::on_odom(const nav_msgs::msg::Odometry & odom)
{
  OdomState state;
  state.linear = odom.twist.twist.linear.x;
  state.angular = odom.twist.twist.angular.z;
  const int64_t now_ns = monotonic_ns();
  arbiter_.odom(state, now_ns);
  if (telemetry_) {
    telemetry_->update_odom(odom);
  }
}

void ControlNode::on_diagnostics(
  const diagnostic_msgs::msg::DiagnosticArray & array)
{
  for (const auto & status : array.status) {
    if (status.name != kEstopDiagnosticName) {
      continue;
    }
    bool requested = false;
    bool mcu_active = false;
    bool seen_requested = false;
    for (const auto & value : status.values) {
      if (value.key == "requested") {
        requested = value.value == "engaged";
        seen_requested = true;
      } else if (value.key == "mcu_active") {
        mcu_active = value.value == "true";
      }
    }
    if (!seen_requested) {
      continue;
    }
    gateway_seen_ = true;
    last_gateway_estop_ns_ = monotonic_ns();
    gateway_estop_latched_ = requested || mcu_active;
    if (requested && !local_estop_) {
      // Somebody hit the physical button: latch here too, so the Data node
      // stops feeding the chain even before the gateway's timeout fires.
      request_estop("physical_estop", last_gateway_estop_ns_);
    }
    if (!gateway_estop_latched_ && local_estop_) {
      // The gateway has acknowledged the release.  The local latch clears but
      // motion stays disarmed: the operator still has to re-arm explicitly.
      local_estop_ = false;
      arbiter_.release_estop(last_gateway_estop_ns_);
      RCLCPP_INFO(get_logger(), "E-stop released by the gateway; re-arm required");
    }
  }
  if (telemetry_) {
    telemetry_->update_diagnostics(array, monotonic_ns());
  }
}

std::string ControlNode::state_descriptor(const ControlState & state) const
{
  std::string key = authority_mode_name(state.mode);
  key += '|';
  key += state.active_controller_id;
  key += state.estop.latched ? "|estop" : "|";
  key += state.motion_armed ? "|armed" : "|disarmed";
  key += '|';
  key += state.last_transition_reason;
  key += '|';
  key += state.last_reject_reason;
  return key;
}

TelemetrySnapshot ControlNode::build_control_snapshot(int64_t now_ns) const
{
  const ControlState & state = arbiter_.state();
  TelemetrySnapshot snapshot;
  snapshot.mode = state.mode;
  snapshot.active_controller_id = state.active_controller_id;
  snapshot.estop_latched = state.estop.latched;
  snapshot.motion_armed = state.motion_armed;
  snapshot.nav_goal_state = state.nav_goal_state;
  // Lease left before this snapshot is sent, bounded by the configured lease.
  snapshot.lease_remaining_ms = arbiter_.lease_remaining_ms(now_ns);
  snapshot.last_reject_reason = state.last_reject_reason;
  snapshot.last_transition_reason = state.last_transition_reason;
  snapshot.speed_limit = arbiter_.params().limits.max_linear_mps;
  snapshot.steer_limit = arbiter_.params().limits.max_steer_rad;
  snapshot.last_command_age_ms = state.remote_frame_seen ?
    (now_ns - state.remote_last_frame_ns) / 1'000'000 : 0;
  snapshot.local_override_active = false;
  snapshot.control_latency_ms_p95 = control_latency_.percentile(0.95);
  snapshot.arbiter_latency_ms_p95 = arbiter_latency_.percentile(0.95);
  snapshot.signaling_state = signaling_ ? signaling_->state() : "disabled";
  snapshot.data_sessions = static_cast<int>(rtc_->open_sessions());
  snapshot.control_sessions_verified = !jwt_secret_.empty();
  return snapshot;
}

void ControlNode::publish_telemetry(int64_t now_ns)
{
  const ControlState & state = arbiter_.state();
  // Only the descriptor is compared: a live lease changes the JSON on every
  // message, so comparing the JSON itself would republish an idle robot at
  // `telemetry_period_s` forever.  The state is latched (transient_local), so a
  // console that subscribes later still receives the current snapshot.
  const std::string descriptor = state_descriptor(state);
  if (descriptor == last_published_telemetry_) {
    return;
  }
  last_published_telemetry_ = descriptor;
  std_msgs::msg::String message;
  message.data = telemetry_json(build_control_snapshot(now_ns));
  telemetry_pub_->publish(message);
}

void ControlNode::on_telemetry_state_timer()
{
  if (!telemetry_) {
    return;
  }
  const int64_t now_ns = monotonic_ns();
  telemetry_->update_control_state(
    arbiter_.state(), arbiter_.params(), arbiter_.lease_remaining_ms(now_ns),
    control_latency_.percentile(0.95), arbiter_latency_.percentile(0.95), false);
  if (tf_buffer_) {
    telemetry_->update_tf(*tf_buffer_);
  }
  telemetry_->tick(now_ns, wall_ns());
  telemetry_->publish(*rtc_, *sessions_);
}

void ControlNode::on_battery(const sensor_msgs::msg::BatteryState & battery)
{
  if (telemetry_) {
    telemetry_->update_battery(battery);
  }
}

void ControlNode::on_joints(const sensor_msgs::msg::JointState & joints)
{
  if (telemetry_) {
    telemetry_->update_joints(joints);
  }
}

void ControlNode::on_global_map(const nav_msgs::msg::OccupancyGrid & grid)
{
  if (telemetry_) {
    telemetry_->update_global_map(grid);
  }
}

void ControlNode::on_local_map(const nav_msgs::msg::OccupancyGrid & grid)
{
  if (telemetry_) {
    telemetry_->update_local_map(grid);
  }
}

void ControlNode::on_nav_path(const nav_msgs::msg::Path & path)
{
  if (telemetry_) {
    telemetry_->update_nav_path(path);
  }
}

void ControlNode::on_nav_footprint(const geometry_msgs::msg::PolygonStamped & footprint)
{
  if (telemetry_) {
    telemetry_->update_nav_footprint(footprint);
  }
}

void ControlNode::on_goal_pose(const geometry_msgs::msg::PoseStamped & pose)
{
  if (telemetry_) {
    telemetry_->update_goal_pose(pose);
  }
  if (nav_goals_) {
    // RViz goals enter Nav2 directly; tracking them here is what lets the
    // arbiter cancel them outside AUTO and report them as source=rviz.
    nav_goals_->note_goal_pose(monotonic_ns());
  }
}

void ControlNode::on_audio_state(const std_msgs::msg::String & state)
{
  if (telemetry_) {
    telemetry_->update_audio_json(state.data);
  }
}
}  // namespace robot_webrtc::control
