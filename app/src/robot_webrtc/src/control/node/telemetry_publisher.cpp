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
#include "robot_webrtc/control/node/telemetry_publisher.hpp"

#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include <action_msgs/msg/goal_status.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include "robot_webrtc/common/json/json_object.hpp"
#include "robot_webrtc/control/session/control_session.hpp"
#include "robot_webrtc/control/transport/webrtc_data_session.hpp"

namespace robot_webrtc::control
{
using common::JsonObject;
using common::JsonValue;

namespace
{
double finite_or_zero(double value)
{
  return std::isfinite(value) ? value : 0.0;
}

double quaternion_yaw(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

bool convert_grid(
  const nav_msgs::msg::OccupancyGrid & message, const std::string & default_frame,
  MapGrid & out)
{
  const auto & info = message.info;
  if (info.width == 0 || info.height == 0 || info.width > 8192 || info.height > 8192) {
    return false;
  }
  if (message.data.size() != static_cast<size_t>(info.width) * info.height) {
    return false;
  }
  if (!std::isfinite(info.resolution) || info.resolution <= 0.0 ||
    !std::isfinite(info.origin.position.x) || !std::isfinite(info.origin.position.y))
  {
    return false;
  }
  out.width = info.width;
  out.height = info.height;
  out.resolution = info.resolution;
  out.origin_x = info.origin.position.x;
  out.origin_y = info.origin.position.y;
  out.frame_id = message.header.frame_id.empty() ? default_frame : message.header.frame_id;
  out.data.assign(message.data.begin(), message.data.end());
  return true;
}

std::string goal_id_hex(const std::array<uint8_t, 16> & uuid)
{
  static const char * hex = "0123456789abcdef";
  std::string out;
  out.reserve(32);
  for (const uint8_t byte : uuid) {
    out.push_back(hex[(byte >> 4) & 0xF]);
    out.push_back(hex[byte & 0xF]);
  }
  return out;
}

const char * goal_status_name(uint8_t status)
{
  switch (status) {
    case action_msgs::msg::GoalStatus::STATUS_ACCEPTED: return "accepted";
    case action_msgs::msg::GoalStatus::STATUS_EXECUTING: return "executing";
    case action_msgs::msg::GoalStatus::STATUS_CANCELING: return "canceling";
    case action_msgs::msg::GoalStatus::STATUS_SUCCEEDED: return "succeeded";
    case action_msgs::msg::GoalStatus::STATUS_CANCELED: return "canceled";
    case action_msgs::msg::GoalStatus::STATUS_ABORTED: return "aborted";
    default: return "unknown";
  }
}

bool is_active_status(uint8_t status)
{
  return status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
         status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
         status == action_msgs::msg::GoalStatus::STATUS_CANCELING;
}

bool is_terminal_status(uint8_t status)
{
  return status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED ||
         status == action_msgs::msg::GoalStatus::STATUS_CANCELED ||
         status == action_msgs::msg::GoalStatus::STATUS_ABORTED;
}

bool newer_stamp(const builtin_interfaces::msg::Time & a, const builtin_interfaces::msg::Time & b)
{
  return a.sec > b.sec || (a.sec == b.sec && a.nanosec > b.nanosec);
}

std::string level_to_service_health(int level)
{
  switch (level) {
    case diagnostic_msgs::msg::DiagnosticStatus::OK: return "ok";
    case diagnostic_msgs::msg::DiagnosticStatus::WARN: return "degraded";
    case diagnostic_msgs::msg::DiagnosticStatus::ERROR: return "error";
    case diagnostic_msgs::msg::DiagnosticStatus::STALE: return "error";
    default: return "unknown";
  }
}

bool find_value(
  const diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key,
  std::string & out)
{
  for (const auto & value : status.values) {
    if (value.key == key) {
      out = value.value;
      return true;
    }
  }
  return false;
}

std::string lower_copy(const std::string & value)
{
  std::string out = value;
  std::transform(
    out.begin(), out.end(), out.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return out;
}

bool read_bool(const JsonObject & object, const char * key, bool & out)
{
  JsonValue value;
  if (!object.get(key, value) || !value.is_bool()) {
    return false;
  }
  out = value.boolean;
  return true;
}

bool read_number(const JsonObject & object, const char * key, double & out)
{
  JsonValue value;
  if (!object.get(key, value) || !value.is_number() || !std::isfinite(value.number)) {
    return false;
  }
  out = value.number;
  return true;
}

bool contains(const std::string & haystack, const char * needle)
{
  return haystack.find(needle) != std::string::npos;
}
}  // namespace

TelemetryPublisher::TelemetryPublisher(TelemetryPublisherConfig config)
: config_(config),
  stream_(TelemetryStreamConfig{config.health_period_ns, config.max_state_bytes}),
  maps_(
    config.map_chunk_bytes < 1024 ? 1024 :
    (config.map_chunk_bytes > kMapChunkMaxBytes ? kMapChunkMaxBytes : config.map_chunk_bytes)),
  board_health_enabled_(config.board_health_enabled)
{
  if (!std::isfinite(config_.local_map_max_hz) ||
    config_.local_map_max_hz < 2.0 || config_.local_map_max_hz > 5.0)
  {
    config_.local_map_max_hz = TelemetryPublisherConfig{}.local_map_max_hz;
  }
}

void TelemetryPublisher::refresh_pose()
{
  TelemetryPose & pose = stream_.state().pose;
  if (have_map_pose_) {
    pose.frame_id = map_frame_;
    pose.x = finite_or_zero(map_x_);
    pose.y = finite_or_zero(map_y_);
    pose.yaw_rad = finite_or_zero(map_yaw_);
  } else if (have_odom_) {
    pose.frame_id = odom_frame_;
    pose.x = finite_or_zero(odom_x_);
    pose.y = finite_or_zero(odom_y_);
    pose.yaw_rad = finite_or_zero(odom_yaw_);
  } else {
    pose.frame_id = "map";
    pose.x = 0.0;
    pose.y = 0.0;
    pose.yaw_rad = 0.0;
  }
  pose.vx_mps = finite_or_zero(odom_vx_);
  pose.wz_radps = finite_or_zero(odom_wz_);
}

void TelemetryPublisher::refresh_nav_state()
{
  TelemetryNav & nav = stream_.state().nav;
  nav.state = nav_state_;
  nav.goal_id = nav_goal_id_;
  nav.source = nav_source_;
  nav.has_goal = nav_has_goal_;
  nav.goal = nav_goal_;
  nav.waypoints = nav_waypoints_;
  nav.current_index = nav_current_index_;
  nav.path = nav_path_;
  nav.footprint = nav_footprint_;
  nav.global_map_version = maps_.version("global");
  nav.local_map_version = maps_.version("local");
  if (nav_has_goal_) {
    const TelemetryPose & pose = stream_.state().pose;
    nav.goal_distance_m = std::hypot(nav_goal_.x - pose.x, nav_goal_.y - pose.y);
  } else {
    nav.goal_distance_m = 0.0;
  }
}

std::string TelemetryPublisher::degraded_reason() const
{
  std::string reason;
  const auto add = [&reason](const char * name, const std::string & status) {
      if (status == "degraded" || status == "error") {
        if (!reason.empty()) {
          reason += ",";
        }
        reason += name;
        reason += "=";
        reason += status;
      }
    };
  add("av", services_.av);
  add("rkaiq", services_.rkaiq);
  add("can0", services_.can0);
  add("audio", services_.audio);
  add("encoder", services_.encoder);
  add("npu", services_.npu);
  if (diagnostics_level_ >= diagnostic_msgs::msg::DiagnosticStatus::ERROR &&
    !diagnostics_summary_.empty())
  {
    if (!reason.empty()) {
      reason += ";";
    }
    reason += "diagnostics:";
    reason += diagnostics_summary_.substr(0, 120);
  }
  return reason;
}

void TelemetryPublisher::update_odom(const nav_msgs::msg::Odometry & odom)
{
  const auto & pose = odom.pose.pose;
  odom_x_ = pose.position.x;
  odom_y_ = pose.position.y;
  odom_yaw_ = quaternion_yaw(pose.orientation);
  odom_vx_ = odom.twist.twist.linear.x;
  odom_wz_ = odom.twist.twist.angular.z;
  odom_frame_ = odom.header.frame_id.empty() ? "odom" : odom.header.frame_id;
  odom_child_frame_ = odom.child_frame_id.empty() ?
    (odom.header.frame_id.empty() ? "base_footprint" : odom.header.frame_id) :
    odom.child_frame_id;
  have_odom_ = true;
  refresh_pose();
  TelemetryVehicle & vehicle = stream_.state().vehicle;
  vehicle.speed_mps = finite_or_zero(odom_vx_);
  // Ackermann differential: v_x = (v_l + v_r) / 2, w_z = (v_r - v_l) / track.
  const double half_track = config_.wheel_track_width_m * 0.5;
  vehicle.wheel_speeds_mps[0] = finite_or_zero(odom_vx_ - odom_wz_ * half_track);
  vehicle.wheel_speeds_mps[1] = finite_or_zero(odom_vx_ + odom_wz_ * half_track);
}

void TelemetryPublisher::set_pose_in_map(
  double x, double y, double yaw, bool valid, const std::string & frame_id)
{
  if (valid && std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw)) {
    have_map_pose_ = true;
    map_x_ = x;
    map_y_ = y;
    map_yaw_ = yaw;
    map_frame_ = frame_id.empty() ? "map" : frame_id;
  } else {
    have_map_pose_ = false;
  }
  refresh_pose();
}

void TelemetryPublisher::update_tf(const tf2_ros::Buffer & buffer)
{
  bool map_pose_valid = false;
  double map_x = 0.0;
  double map_y = 0.0;
  double map_yaw = 0.0;
  if (have_odom_) {
    if (odom_frame_ == "map") {
      map_x = odom_x_;
      map_y = odom_y_;
      map_yaw = odom_yaw_;
      map_pose_valid = true;
    } else {
      try {
        const auto transform = buffer.lookupTransform(
          "map", odom_frame_, tf2::TimePointZero);
        const double yaw_t = quaternion_yaw(transform.transform.rotation);
        map_x = transform.transform.translation.x +
          std::cos(yaw_t) * odom_x_ - std::sin(yaw_t) * odom_y_;
        map_y = transform.transform.translation.y +
          std::sin(yaw_t) * odom_x_ + std::cos(yaw_t) * odom_y_;
        map_yaw = yaw_t + odom_yaw_;
        map_pose_valid = true;
      } catch (const tf2::TransformException &) {
        // No map->odom yet (localization offline): keep the odom-frame pose
        // and label its frame honestly instead of pretending it is in map.
      }
    }
  }
  set_pose_in_map(map_x, map_y, map_yaw, map_pose_valid, "map");

  bool map_to_odom_valid = false;
  double to_x = 0.0;
  double to_y = 0.0;
  double to_yaw = 0.0;
  try {
    const auto transform = buffer.lookupTransform(
      "map", "odom", tf2::TimePointZero);
    to_x = transform.transform.translation.x;
    to_y = transform.transform.translation.y;
    to_yaw = quaternion_yaw(transform.transform.rotation);
    map_to_odom_valid = true;
  } catch (const tf2::TransformException &) {
    // The local costmap metadata marks map_to_odom.valid=false until
    // localization publishes map->odom.
  }
  set_map_to_odom(to_x, to_y, to_yaw, map_to_odom_valid);
}

void TelemetryPublisher::update_battery(const sensor_msgs::msg::BatteryState & battery)
{
  TelemetryVehicle & vehicle = stream_.state().vehicle;
  // sensor_msgs/BatteryState::percentage is a 0..1 fraction; telemetry exposes
  // percent on the 0..100 wire contract.
  vehicle.battery_percent = std::isfinite(battery.percentage) ?
    std::clamp(static_cast<double>(battery.percentage) * 100.0, 0.0, 100.0) : 0.0;
  vehicle.voltage_v = std::isfinite(battery.voltage) ?
    static_cast<double>(battery.voltage) : 0.0;
  vehicle.charging = battery.power_supply_status ==
    sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
}

void TelemetryPublisher::update_joints(const sensor_msgs::msg::JointState & joints)
{
  TelemetryVehicle & vehicle = stream_.state().vehicle;
  vehicle.joints.clear();
  const size_t count = std::min({joints.name.size(), joints.position.size(), size_t{16}});
  vehicle.joints.reserve(count);
  bool steer_found = false;
  for (size_t i = 0; i < count; ++i) {
    TelemetryJoint joint;
    joint.name = joints.name[i];
    joint.position = finite_or_zero(joints.position[i]);
    if (!steer_found && joint.name.find("steer") != std::string::npos) {
      vehicle.steer_rad = joint.position;
      steer_found = true;
    }
    vehicle.joints.push_back(std::move(joint));
  }
  if (!steer_found) {
    vehicle.steer_rad = 0.0;
  }
}

void TelemetryPublisher::update_diagnostics(
  const diagnostic_msgs::msg::DiagnosticArray & diagnostics)
{
  if (diagnostics.status.empty()) {
    return;
  }
  int worst_level = -1;
  std::string summary;
  int can_level = -1;
  for (const auto & status : diagnostics.status) {
    const int level = status.level;
    if (worst_level < 0 || level > worst_level) {
      worst_level = level;
      summary = status.name;
      if (!status.message.empty()) {
        summary += ": ";
        summary += status.message;
      }
    }
    const std::string name = lower_copy(status.name);
    if (status.name == "robot_webrtc_av") {
      services_.av = level_to_service_health(level);
      std::string value;
      if (find_value(status, "encode.available", value)) {
        services_.encoder = value == "true" ? "ok" : "disabled";
      }
      if (find_value(status, "audio.available", value)) {
        services_.audio = value == "true" ? "ok" : "disabled";
      }
      if (find_value(status, "rknn.available", value) ||
        find_value(status, "npu.available", value))
      {
        services_.npu = value == "true" ? "ok" : "disabled";
      }
      bool capture_enabled = true;
      bool capture_running = false;
      const bool have_enabled = find_value(status, "capture.enabled", value);
      if (have_enabled) {
        capture_enabled = value == "true";
      }
      if (find_value(status, "capture.running", value)) {
        capture_running = value == "true";
      }
      TelemetryAudio & audio = stream_.state().audio;
      if (find_value(status, "audio.ptt_active", value)) {
        audio.ptt_active = value == "true";
      }
      if (find_value(status, "audio.speaker_muted", value)) {
        audio.speaker_muted = value == "true";
      }
      if (find_value(status, "audio.mic_muted", value)) {
        audio.mic_muted = value == "true";
      }
      if (find_value(status, "audio.degraded", value)) {
        audio.degraded = value == "true";
      }
      if (find_value(status, "audio.volume", value)) {
        char * end = nullptr;
        const double volume = std::strtod(value.c_str(), &end);
        if (end != value.c_str() && std::isfinite(volume)) {
          audio.volume = std::max(0.0, volume);
        }
      }
      if (have_enabled && !capture_enabled) {
        services_.rkaiq = "disabled";
      } else if (capture_running) {
        services_.rkaiq = level >= diagnostic_msgs::msg::DiagnosticStatus::WARN ?
          level_to_service_health(level) : "ok";
      } else if (have_enabled) {
        services_.rkaiq = "degraded";
      }
    } else if (status.name.rfind("CAN ", 0) == 0 || status.name == "STM32 System Status") {
      can_level = std::max(can_level, level);
      std::string value;
      bool battery_valid = false;
      if (find_value(status, "battery_valid", value)) {
        battery_valid = value == "true";
      }
      if (battery_valid && find_value(status, "battery_mV", value)) {
        char * end = nullptr;
        const double millivolts = std::strtod(value.c_str(), &end);
        if (end != value.c_str() && std::isfinite(millivolts) && millivolts > 0.0) {
          stream_.state().vehicle.voltage_v = millivolts / 1000.0;
        }
      }
    } else if (name.find("rkaiq") != std::string::npos) {
      services_.rkaiq = level_to_service_health(level);
    } else if (name.find("audio") != std::string::npos) {
      services_.audio = level_to_service_health(level);
    } else if (contains(name, "encode") || contains(name, "mpp")) {
      services_.encoder = level_to_service_health(level);
    } else if (contains(name, "rknn") || contains(name, "npu")) {
      services_.npu = level_to_service_health(level);
    }
  }
  if (can_level >= 0) {
    services_.can0 = level_to_service_health(can_level);
  }
  diagnostics_level_ = std::max(0, worst_level);
  diagnostics_summary_ = summary;
  TelemetryState & state = stream_.state();
  state.health.services = services_;
  state.vehicle.diagnostics_level = diagnostics_level_;
  state.vehicle.diagnostics_summary = diagnostics_summary_;
}

void TelemetryPublisher::update_audio_json(const std::string & payload)
{
  JsonObject object;
  std::string error;
  if (!object.parse(payload.data(), payload.size(), error)) {
    return;
  }
  TelemetryAudio & audio = stream_.state().audio;
  bool value = false;
  if (read_bool(object, "ptt_active", value)) {
    audio.ptt_active = value;
  }
  if (read_bool(object, "speaker_muted", value)) {
    audio.speaker_muted = value;
  }
  if (read_bool(object, "mic_muted", value)) {
    audio.mic_muted = value;
  }
  double number = 0.0;
  if (read_number(object, "volume", number)) {
    audio.volume = std::max(0.0, number);
  }
  if (read_bool(object, "degraded", value)) {
    audio.degraded = value;
  }
}

void TelemetryPublisher::update_global_map(const nav_msgs::msg::OccupancyGrid & grid)
{
  MapGrid converted;
  if (convert_grid(grid, "map", converted)) {
    pending_global_ = std::move(converted);
    global_map_pending_ = true;
  }
}

void TelemetryPublisher::update_local_map(const nav_msgs::msg::OccupancyGrid & grid)
{
  MapGrid converted;
  if (convert_grid(grid, "odom", converted)) {
    pending_local_ = std::move(converted);
    local_map_pending_ = true;
  }
}

void TelemetryPublisher::set_map_to_odom(double x, double y, double yaw, bool valid)
{
  map_to_odom_.x = finite_or_zero(x);
  map_to_odom_.y = finite_or_zero(y);
  map_to_odom_.yaw = finite_or_zero(yaw);
  map_to_odom_.valid = valid;
}

void TelemetryPublisher::update_nav_path(const nav_msgs::msg::Path & path)
{
  nav_path_.clear();
  const size_t count = std::min(path.poses.size(), size_t{1024});
  nav_path_.reserve(count);
  for (size_t i = 0; i < count; ++i) {
    const auto & position = path.poses[i].pose.position;
    if (!std::isfinite(position.x) || !std::isfinite(position.y)) {
      continue;
    }
    TelemetryPoint point;
    point.x = position.x;
    point.y = position.y;
    nav_path_.push_back(point);
  }
  refresh_nav_state();
}

void TelemetryPublisher::update_nav_footprint(
  const geometry_msgs::msg::PolygonStamped & footprint)
{
  nav_footprint_.clear();
  const size_t count = std::min(footprint.polygon.points.size(), size_t{64});
  nav_footprint_.reserve(count);
  for (size_t i = 0; i < count; ++i) {
    const auto & point = footprint.polygon.points[i];
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      continue;
    }
    TelemetryPoint out;
    out.x = point.x;
    out.y = point.y;
    nav_footprint_.push_back(out);
  }
  refresh_nav_state();
}

void TelemetryPublisher::update_goal_pose(const geometry_msgs::msg::PoseStamped & pose)
{
  const auto & position = pose.pose.position;
  if (!std::isfinite(position.x) || !std::isfinite(position.y)) {
    return;
  }
  nav_has_goal_ = true;
  nav_goal_.x = position.x;
  nav_goal_.y = position.y;
  nav_goal_.yaw = quaternion_yaw(pose.pose.orientation);
  nav_source_ = "rviz";
  nav_waypoints_ = {nav_goal_};
  nav_current_index_ = 0;
  nav_goal_id_.clear();
  nav_state_ = "accepted";
  nav_waiting_for_goal_id_ = true;
  refresh_nav_state();
}

void TelemetryPublisher::update_nav_status(
  const action_msgs::msg::GoalStatusArray & statuses)
{
  if (statuses.status_list.empty()) {
    return;
  }
  const action_msgs::msg::GoalStatus * active = nullptr;
  const action_msgs::msg::GoalStatus * terminal = nullptr;
  for (const auto & status : statuses.status_list) {
    if (is_active_status(status.status)) {
      if (active == nullptr || newer_stamp(status.goal_info.stamp, active->goal_info.stamp)) {
        active = &status;
      }
    } else if (is_terminal_status(status.status)) {
      if (terminal == nullptr ||
        newer_stamp(status.goal_info.stamp, terminal->goal_info.stamp))
      {
        terminal = &status;
      }
    }
  }
  if (active != nullptr) {
    const std::string id = goal_id_hex(active->goal_info.goal_id.uuid);
    nav_waiting_for_goal_id_ = false;
    if (nav_goal_id_ != id) {
      nav_goal_id_ = id;
      if (nav_waypoints_.empty() && nav_has_goal_) {
        nav_waypoints_ = {nav_goal_};
        nav_current_index_ = 0;
      }
    }
    nav_state_ = goal_status_name(active->status);
  } else if (terminal != nullptr) {
    const std::string id = goal_id_hex(terminal->goal_info.goal_id.uuid);
    const bool active_state = nav_state_ == "accepted" ||
      nav_state_ == "executing" || nav_state_ == "canceling";
    if (nav_waiting_for_goal_id_ && nav_goal_id_.empty()) {
      // A newly requested goal is waiting for its own active status; the
      // terminal entry still in the array belongs to the previous goal.
    } else if (!nav_goal_id_.empty() && (nav_goal_id_ == id || active_state)) {
      nav_goal_id_ = id;
      nav_state_ = goal_status_name(terminal->status);
      nav_waiting_for_goal_id_ = false;
    }
  }
  refresh_nav_state();
}

void TelemetryPublisher::update_control_state(
  const ControlState & state, const ArbiterParams & params,
  int64_t lease_remaining_ms, double control_latency_p95_ms,
  double arbiter_latency_p95_ms, bool local_override_active)
{
  TelemetryVehicle & vehicle = stream_.state().vehicle;
  vehicle.estop_latched = state.estop.latched;
  vehicle.motion_armed = state.motion_armed;
  vehicle.authority_mode = authority_mode_name(state.mode);
  vehicle.active_controller_id = state.active_controller_id;
  vehicle.lease_remaining_ms = lease_remaining_ms;
  vehicle.last_reject_reason = state.last_reject_reason;
  vehicle.last_transition_reason = state.last_transition_reason;
  vehicle.speed_limit_mps = params.limits.max_linear_mps;
  vehicle.steer_limit_rad = params.limits.max_steer_rad;
  vehicle.local_override_active = local_override_active;
  vehicle.control_latency_p95_ms = control_latency_p95_ms;
  vehicle.arbiter_latency_p95_ms = arbiter_latency_p95_ms;
}

void TelemetryPublisher::set_nav_goal(
  const std::vector<TelemetryPoint> & waypoints, const std::string & source,
  const std::string & goal_id)
{
  nav_waypoints_ = waypoints;
  nav_has_goal_ = !waypoints.empty();
  if (nav_has_goal_) {
    nav_goal_ = waypoints.front();
  }
  nav_source_ = source;
  nav_goal_id_ = goal_id;
  nav_current_index_ = nav_has_goal_ ? 0 : -1;
  nav_state_ = nav_has_goal_ ? "accepted" : "idle";
  nav_waiting_for_goal_id_ = goal_id.empty();
  refresh_nav_state();
}

void TelemetryPublisher::set_nav_current_index(int index)
{
  nav_current_index_ = index;
  refresh_nav_state();
}

void TelemetryPublisher::set_nav_state(const std::string & state)
{
  nav_state_ = state;
  refresh_nav_state();
}

void TelemetryPublisher::tick(int64_t mono_ns, int64_t epoch_ns)
{
  TelemetryState & state = stream_.state();
  health_due_this_tick_ = stream_.health_due(mono_ns);
  if (health_due_this_tick_) {
    if (board_health_enabled_) {
      board_health_.sample(mono_ns);
      const BoardHealthSample & sample = board_health_.sample_data();
      TelemetryHealth & health = state.health;
      health.cpu_avg_percent = sample.cpu_avg_percent;
      health.cpu_per_core = sample.cpu_per_core;
      health.npu_util_percent = sample.npu_util_percent;
      health.npu_freq_mhz = sample.npu_freq_mhz;
      health.memory_used_mb = sample.memory_used_mb;
      health.memory_total_mb = sample.memory_total_mb;
      health.temperature_c = sample.temperature_c;
      health.network_rx_bps = sample.network_rx_bps;
      health.network_tx_bps = sample.network_tx_bps;
      health.uptime_s = sample.uptime_s;
    }
    stream_.mark_health_sent(mono_ns);
  }
  state.health.services = services_;
  state.degraded_reason = degraded_reason();

  if (global_map_pending_) {
    maps_.update_global(pending_global_);
    global_map_pending_ = false;
  }
  if (local_map_pending_) {
    const int64_t min_interval_ns =
      static_cast<int64_t>(1e9 / config_.local_map_max_hz);
    if (!have_local_map_build_ ||
      mono_ns - last_local_map_build_ns_ >= min_interval_ns)
    {
      maps_.update_local(pending_local_, map_to_odom_);
      last_local_map_build_ns_ = mono_ns;
      have_local_map_build_ = true;
      local_map_pending_ = false;
    }
  }
  refresh_nav_state();
  stream_.begin_tick(mono_ns, epoch_ns);
}

void TelemetryPublisher::publish(
  WebRtcDataSession & rtc, const ControlSessionManager & sessions)
{
  const auto authenticated = sessions.authenticated_sessions();
  std::vector<std::string> active;
  active.reserve(authenticated.size());
  for (const auto & entry : authenticated) {
    const std::string & id = entry.first;
    active.push_back(id);
    SessionState & sent = session_states_[id];
    if (rtc.channel_open(id, "telemetry-state")) {
      // A new session gets health in its very first snapshot even when the
      // 1 Hz health tick is not due yet; later messages only carry it at 1 Hz.
      const bool include_health =
        health_was_due_this_tick() || !sent.state_sent;
      const std::string json = state_json(role_name(entry.second), include_health);
      if (rtc.send_telemetry_state(id, json)) {
        sent.state_sent = true;
      }
    }
    if (!rtc.channel_open(id, "telemetry-map")) {
      continue;
    }
    const auto send_map = [this, &rtc, &id](
      const std::string & kind, uint64_t & sent_version) {
        const uint64_t version = maps_.version(kind);
        if (version == 0 || sent_version == version) {
          return;
        }
        for (const auto & chunk : maps_.chunks(kind)) {
          if (!rtc.send_telemetry_map(id, chunk.data(), chunk.size())) {
            return;
          }
        }
        sent_version = version;
      };
    send_map("global", sent.global_sent);
    send_map("local", sent.local_sent);
  }
  // A session that closed or lost auth must not keep stale snapshot state: a
  // reconnect with the same id has to start from a complete snapshot.
  for (auto it = session_states_.begin(); it != session_states_.end(); ) {
    bool present = false;
    for (const std::string & id : active) {
      if (id == it->first) {
        present = true;
        break;
      }
    }
    if (present) {
      ++it;
    } else {
      it = session_states_.erase(it);
    }
  }
}

void TelemetryPublisher::reset_session(const std::string & session_id)
{
  session_states_.erase(session_id);
}

std::string TelemetryPublisher::state_json(
  const std::string & role, bool include_health) const
{
  return stream_.render(role, include_health);
}
}  // namespace robot_webrtc::control
