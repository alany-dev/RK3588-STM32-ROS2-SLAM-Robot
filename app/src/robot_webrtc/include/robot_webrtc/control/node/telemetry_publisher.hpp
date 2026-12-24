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

#include <cstdint>
#include <string>
#include <vector>

#include <action_msgs/msg/goal_status_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "robot_webrtc/control/arbiter/control_arbiter.hpp"
#include "robot_webrtc/control/telemetry/board_health.hpp"
#include "robot_webrtc/control/telemetry/map_snapshot.hpp"
#include "robot_webrtc/control/telemetry/telemetry_state.hpp"

// Data-node collaborator (ticket 14): turns ROS inputs into the 10 Hz
// `telemetry-state` snapshot and the versioned `telemetry-map` snapshots.
// It owns no ROS entities and no transport: ControlNode feeds messages in and
// sends the produced strings/chunks to authenticated DataChannel sessions.
namespace robot_webrtc::control
{
struct TelemetryPublisherConfig
{
  int64_t state_period_ns = 100'000'000;
  int64_t health_period_ns = 1'000'000'000;
  size_t max_state_bytes = kTelemetryStateMaxBytes;
  size_t map_chunk_bytes = kMapChunkMaxBytes;
  double local_map_max_hz = 4.0;
  bool board_health_enabled = true;
};

class TelemetryPublisher
{
public:
  explicit TelemetryPublisher(TelemetryPublisherConfig config = TelemetryPublisherConfig());

  // ROS input adapters (called from ControlNode callbacks).
  void update_odom(const nav_msgs::msg::Odometry & odom, int64_t mono_ns);
  void set_pose_in_map(
    double x, double y, double yaw, bool valid, const std::string & frame_id);
  void update_battery(const sensor_msgs::msg::BatteryState & battery);
  void update_joints(const sensor_msgs::msg::JointState & joints);
  void update_diagnostics(const diagnostic_msgs::msg::DiagnosticArray & diagnostics);
  void update_audio_json(const std::string & payload);
  void update_global_map(const nav_msgs::msg::OccupancyGrid & grid);
  void update_local_map(const nav_msgs::msg::OccupancyGrid & grid);
  void set_map_to_odom(double x, double y, double yaw, bool valid);
  void update_nav_path(const nav_msgs::msg::Path & path);
  void update_nav_footprint(const geometry_msgs::msg::PolygonStamped & footprint);
  void update_goal_pose(const geometry_msgs::msg::PoseStamped & pose);
  void update_nav_status(const action_msgs::msg::GoalStatusArray & statuses);
  void update_control_state(
    const ControlState & state, const ArbiterParams & params,
    int64_t lease_remaining_ms, double control_latency_p95_ms,
    double arbiter_latency_p95_ms, bool local_override_active);

  // Hooks for ticket 15 (Web/RViz goal requests): the Data node will record
  // the accepted route here so telemetry-state.nav echoes the active goal.
  void set_nav_goal(
    const std::vector<TelemetryPoint> & waypoints, const std::string & source,
    const std::string & goal_id = "");
  void set_nav_current_index(int index);
  void set_nav_state(const std::string & state);

  // Advances the 10 Hz clock, samples the 1 Hz health block, builds pending
  // map snapshots (local throttled to 2-5 Hz) and refreshes the sequence.
  void tick(int64_t mono_ns, int64_t epoch_ns);

  bool health_was_due_this_tick() const {return health_due_this_tick_;}
  std::string state_json(const std::string & role, bool include_health) const;
  const TelemetryState & state() const {return stream_.state();}
  const MapSnapshotCache & maps() const {return maps_;}
  MapSnapshotCache & maps() {return maps_;}

private:
  TelemetryPublisherConfig config_;
  TelemetryStream stream_;
  BoardHealthCollector board_health_;
  MapSnapshotCache maps_;
  bool board_health_enabled_ = true;
  bool health_due_this_tick_ = false;
  bool have_local_map_build_ = false;
  int64_t last_local_map_build_ns_ = 0;

  bool have_odom_ = false;
  double odom_x_ = 0.0;
  double odom_y_ = 0.0;
  double odom_yaw_ = 0.0;
  double odom_vx_ = 0.0;
  double odom_wz_ = 0.0;
  std::string odom_frame_ = "odom";
  bool have_map_pose_ = false;
  double map_x_ = 0.0;
  double map_y_ = 0.0;
  double map_yaw_ = 0.0;
  std::string map_frame_ = "map";

  bool global_map_pending_ = false;
  MapGrid pending_global_;
  bool local_map_pending_ = false;
  MapGrid pending_local_;
  MapToOdom map_to_odom_;

  TelemetryServices services_;
  int diagnostics_level_ = 0;
  std::string diagnostics_summary_;

  std::string nav_state_ = "idle";
  std::string nav_goal_id_;
  std::string nav_source_;
  bool nav_has_goal_ = false;
  TelemetryPoint nav_goal_;
  std::vector<TelemetryPoint> nav_waypoints_;
  int nav_current_index_ = -1;
  std::vector<TelemetryPoint> nav_path_;
  std::vector<TelemetryPoint> nav_footprint_;
  bool nav_waiting_for_goal_id_ = false;

  void refresh_nav_state();
  void refresh_pose();
  std::string degraded_reason() const;
};
}  // namespace robot_webrtc::control
