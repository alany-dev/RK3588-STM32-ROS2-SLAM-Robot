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

#include <tf2/exceptions.h>
#include <tf2/time.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <set>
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

double quaternion_yaw(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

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

  TelemetryPublisherConfig telemetry_config;
  telemetry_config.state_period_ns = static_cast<int64_t>(telemetry_state_period_s_ * 1e9);
  telemetry_config.health_period_ns = static_cast<int64_t>(telemetry_health_period_s_ * 1e9);
  telemetry_config.max_state_bytes = static_cast<size_t>(telemetry_max_bytes_);
  telemetry_config.map_chunk_bytes = static_cast<size_t>(telemetry_map_chunk_bytes_);
  telemetry_config.local_map_max_hz = telemetry_local_map_max_hz_;
  telemetry_config.board_health_enabled = telemetry_board_health_enabled_;
  telemetry_ = std::make_unique<TelemetryPublisher>(telemetry_config);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  ControllerSessionConfig session_config;
  session_config.jwt_secret = jwt_secret_;
  session_config.robot_id = robot_id_;
  session_config.allow_unverified_sessions = allow_unverified_sessions_;
  // The takeover gate owns the cancel handshake; the manager only starts it.
  session_config.start_nav_cancel = [this](int64_t now_ns) {begin_nav_cancel(now_ns);};
  sessions_ = std::make_unique<ControlSessionManager>(
    arbiter_, session_config, [this]() {return wall_ns();});

  rtc_ = std::make_unique<WebRtcDataSession>(WebRtcConfig{});

  selected_pub_ = create_publisher<geometry_msgs::msg::Twist>(selected_command_topic_, 10);

  gimbal_pub_ = create_publisher<geometry_msgs::msg::Vector3>("/gimbal_cmd", 10);
  steer_pub_ = create_publisher<std_msgs::msg::Float32>("/steer_cmd", 10);
  estop_pub_ = create_publisher<std_msgs::msg::Bool>(kEstopTopic, 10);
  telemetry_pub_ = create_publisher<std_msgs::msg::String>(
    "/robot_webrtc/control_state", rclcpp::QoS(1).transient_local());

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
  if (!battery_topic_.empty()) {
    battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      battery_topic_, 10,
      [this](const sensor_msgs::msg::BatteryState & battery) {on_battery(battery);});
  }
  if (!joint_states_topic_.empty()) {
    joint_states_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_states_topic_, 10,
      [this](const sensor_msgs::msg::JointState & joints) {on_joints(joints);});
  }
  if (!global_map_topic_.empty()) {
    global_map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      global_map_topic_, rclcpp::QoS(1).reliable().transient_local(),
      [this](const nav_msgs::msg::OccupancyGrid & grid) {on_global_map(grid);});
  }
  if (!local_costmap_topic_.empty()) {
    local_costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      local_costmap_topic_, rclcpp::QoS(10).reliable(),
      [this](const nav_msgs::msg::OccupancyGrid & grid) {on_local_map(grid);});
  }
  if (!nav_path_topic_.empty()) {
    nav_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      nav_path_topic_, 10,
      [this](const nav_msgs::msg::Path & path) {on_nav_path(path);});
  }
  if (!footprint_topic_.empty()) {
    footprint_sub_ = create_subscription<geometry_msgs::msg::PolygonStamped>(
      footprint_topic_, 10,
      [this](const geometry_msgs::msg::PolygonStamped & footprint) {
        on_nav_footprint(footprint);
      });
  }
  if (!goal_pose_topic_.empty()) {
    goal_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_pose_topic_, 10,
      [this](const geometry_msgs::msg::PoseStamped & pose) {on_goal_pose(pose);});
  }
  if (!audio_state_topic_.empty()) {
    audio_state_sub_ = create_subscription<std_msgs::msg::String>(
      audio_state_topic_, 10,
      [this](const std_msgs::msg::String & state) {on_audio_state(state);});
  }

  tick_timer_ = create_wall_timer(
    std::chrono::microseconds(static_cast<int64_t>(tick_period_s_ * 1e6)),
    [this]() {on_tick();});
  telemetry_timer_ = create_wall_timer(
    std::chrono::microseconds(static_cast<int64_t>(telemetry_period_s_ * 1e6)),
    [this]() {publish_telemetry(monotonic_ns());});
  telemetry_state_timer_ = create_wall_timer(
    std::chrono::microseconds(static_cast<int64_t>(telemetry_state_period_s_ * 1e6)),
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
  declare_parameter<bool>(
    "telemetry_board_health_enabled", telemetry_defaults.board_health_enabled);
  declare_parameter<std::string>("telemetry_battery_topic", battery_topic_);
  declare_parameter<std::string>("telemetry_joint_states_topic", joint_states_topic_);
  declare_parameter<std::string>("telemetry_global_map_topic", global_map_topic_);
  declare_parameter<std::string>("telemetry_local_costmap_topic", local_costmap_topic_);
  declare_parameter<std::string>("telemetry_nav_path_topic", nav_path_topic_);
  declare_parameter<std::string>("telemetry_footprint_topic", footprint_topic_);
  declare_parameter<std::string>("telemetry_goal_pose_topic", goal_pose_topic_);
  declare_parameter<std::string>("telemetry_audio_state_topic", audio_state_topic_);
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
  const TelemetryPublisherConfig telemetry_defaults;
  double telemetry_state_period_s = static_cast<double>(telemetry_defaults.state_period_ns) / 1e9;
  double telemetry_health_period_s = static_cast<double>(telemetry_defaults.health_period_ns) / 1e9;
  int64_t telemetry_max_bytes = static_cast<int64_t>(telemetry_defaults.max_state_bytes);
  int64_t telemetry_map_chunk_bytes = static_cast<int64_t>(telemetry_defaults.map_chunk_bytes);
  double telemetry_local_map_max_hz = telemetry_defaults.local_map_max_hz;
  bool telemetry_board_health_enabled = telemetry_defaults.board_health_enabled;
  get_parameter("telemetry_state_period_s", telemetry_state_period_s);
  get_parameter("telemetry_health_period_s", telemetry_health_period_s);
  get_parameter("telemetry_max_bytes", telemetry_max_bytes);
  get_parameter("telemetry_map_chunk_bytes", telemetry_map_chunk_bytes);
  get_parameter("telemetry_local_map_max_hz", telemetry_local_map_max_hz);
  get_parameter("telemetry_board_health_enabled", telemetry_board_health_enabled);
  get_parameter("telemetry_battery_topic", battery_topic_);
  get_parameter("telemetry_joint_states_topic", joint_states_topic_);
  get_parameter("telemetry_global_map_topic", global_map_topic_);
  get_parameter("telemetry_local_costmap_topic", local_costmap_topic_);
  get_parameter("telemetry_nav_path_topic", nav_path_topic_);
  get_parameter("telemetry_footprint_topic", footprint_topic_);
  get_parameter("telemetry_goal_pose_topic", goal_pose_topic_);
  get_parameter("telemetry_audio_state_topic", audio_state_topic_);
  if (telemetry_state_period_s <= 0.0) {
    telemetry_state_period_s = static_cast<double>(telemetry_defaults.state_period_ns) / 1e9;
  }
  if (telemetry_health_period_s <= 0.0) {
    telemetry_health_period_s = static_cast<double>(telemetry_defaults.health_period_ns) / 1e9;
  }
  telemetry_state_period_s_ = telemetry_state_period_s;
  telemetry_health_period_s_ = telemetry_health_period_s;
  telemetry_max_bytes_ = std::clamp<int64_t>(telemetry_max_bytes, 512, 16 * 1024);
  telemetry_map_chunk_bytes_ = std::clamp<int64_t>(
    telemetry_map_chunk_bytes, 1024, static_cast<int64_t>(kMapChunkMaxBytes));
  telemetry_local_map_max_hz_ = telemetry_local_map_max_hz;
  telemetry_board_health_enabled_ = telemetry_board_health_enabled;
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
  telemetry_sessions_.erase(message.session_id);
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
  telemetry_sessions_.erase(session_id);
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
  odom_pose_x_ = odom.pose.pose.position.x;
  odom_pose_y_ = odom.pose.pose.position.y;
  odom_pose_yaw_ = quaternion_yaw(odom.pose.pose.orientation);
  odom_child_frame_ = odom.child_frame_id.empty() ?
    (odom.header.frame_id.empty() ? "base_footprint" : odom.header.frame_id) :
    odom.child_frame_id;
  have_odom_pose_ = true;
  if (telemetry_) {
    telemetry_->update_odom(odom, now_ns);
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
    telemetry_->update_diagnostics(array);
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
  const TelemetrySnapshot snapshot = build_control_snapshot(now_ns);
  telemetry_->update_control_state(
    arbiter_.state(), arbiter_.params(), snapshot.lease_remaining_ms,
    snapshot.control_latency_ms_p95, snapshot.arbiter_latency_ms_p95,
    snapshot.local_override_active);
  update_pose_and_map_tf();
  telemetry_->tick(now_ns, wall_ns());
  send_telemetry_to_sessions();
}

void ControlNode::update_pose_and_map_tf()
{
  if (!telemetry_) {
    return;
  }
  bool map_pose_valid = false;
  double map_x = 0.0;
  double map_y = 0.0;
  double map_yaw = 0.0;
  if (have_odom_pose_ && tf_buffer_) {
    try {
      const auto transform = tf_buffer_->lookupTransform(
        "map", odom_child_frame_, tf2::TimePointZero);
      const double yaw_t = quaternion_yaw(transform.transform.rotation);
      map_x = transform.transform.translation.x +
        std::cos(yaw_t) * odom_pose_x_ - std::sin(yaw_t) * odom_pose_y_;
      map_y = transform.transform.translation.y +
        std::sin(yaw_t) * odom_pose_x_ + std::cos(yaw_t) * odom_pose_y_;
      map_yaw = yaw_t + odom_pose_yaw_;
      map_pose_valid = true;
    } catch (const tf2::TransformException &) {
      // No map->odom yet (localization offline): telemetry falls back to the
      // odom frame rather than pretending the odom pose is in map.
    }
  }
  telemetry_->set_pose_in_map(map_x, map_y, map_yaw, map_pose_valid, "map");

  bool map_to_odom_valid = false;
  double to_x = 0.0;
  double to_y = 0.0;
  double to_yaw = 0.0;
  if (tf_buffer_) {
    try {
      const auto transform = tf_buffer_->lookupTransform(
        "map", "odom", tf2::TimePointZero);
      to_x = transform.transform.translation.x;
      to_y = transform.transform.translation.y;
      to_yaw = quaternion_yaw(transform.transform.rotation);
      map_to_odom_valid = true;
    } catch (const tf2::TransformException &) {
      // The local costmap snapshot carries zeros until localization is ready.
    }
  }
  telemetry_->set_map_to_odom(to_x, to_y, to_yaw, map_to_odom_valid);
}

void ControlNode::send_telemetry_to_sessions()
{
  if (!telemetry_) {
    return;
  }
  const auto sessions = sessions_->authenticated_sessions();
  std::set<std::string> active;
  for (const auto & entry : sessions) {
    const std::string & id = entry.first;
    active.insert(id);
    TelemetrySessionState & sent = telemetry_sessions_[id];
    if (rtc_->channel_open(id, "telemetry-state")) {
      // A new session gets health in its very first snapshot even when the
      // 1 Hz health tick is not due yet; later messages only carry it at 1 Hz.
      const bool include_health =
        telemetry_->health_was_due_this_tick() || !sent.state_sent;
      const std::string json =
        telemetry_->state_json(role_name(entry.second), include_health);
      if (rtc_->send_telemetry_state(id, json)) {
        sent.state_sent = true;
      }
    }
    if (rtc_->channel_open(id, "telemetry-map")) {
      const uint64_t global_version = telemetry_->maps().version("global");
      if (global_version != 0 && sent.global_sent != global_version) {
        bool sent_all = true;
        for (const auto & chunk : telemetry_->maps().chunks("global")) {
          if (!rtc_->send_telemetry_map(id, chunk.data(), chunk.size())) {
            sent_all = false;
            break;
          }
        }
        if (sent_all) {
          sent.global_sent = global_version;
        }
      }
      const uint64_t local_version = telemetry_->maps().version("local");
      if (local_version != 0 && sent.local_sent != local_version) {
        bool sent_all = true;
        for (const auto & chunk : telemetry_->maps().chunks("local")) {
          if (!rtc_->send_telemetry_map(id, chunk.data(), chunk.size())) {
            sent_all = false;
            break;
          }
        }
        if (sent_all) {
          sent.local_sent = local_version;
        }
      }
    }
  }
  // A session that closed or lost auth must not keep stale snapshot state: a
  // reconnect with the same id has to start from a complete snapshot.
  for (auto it = telemetry_sessions_.begin(); it != telemetry_sessions_.end(); ) {
    if (active.find(it->first) == active.end()) {
      it = telemetry_sessions_.erase(it);
    } else {
      ++it;
    }
  }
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
}

void ControlNode::on_audio_state(const std_msgs::msg::String & state)
{
  if (telemetry_) {
    telemetry_->update_audio_json(state.data);
  }
}
}  // namespace robot_webrtc::control
