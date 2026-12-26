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
#pragma once

#include <cstdint>

#include "robot_webrtc/av/perception/perception_types.hpp"

namespace robot_webrtc::av
{
// Default compensation thresholds confirmed by ticket 05 (no adjustments):
// 2 px solid / 2-8 px warning / >8 px hidden, 0.2 m map residual budget,
// 300 ms result TTL, 0.5 s velocity decay and 1.0 s maximum prediction age.
struct CompensationPolicy
{
  double solid_px = 2.0;
  double warn_px = 8.0;
  double hide_px = 8.0;
  double pos_budget_m = 0.2;
  double ttl_ms = 300.0;
  double tau_decay_s = 0.5;
  double max_pred_age_s = 1.0;
  // Unmeasured position terms are kept explicit and configurable so the
  // reported residual never hides them: default 5 cm ego pose and 5 ms time
  // synchronization contributions.
  double ego_pose_sigma_m = 0.05;
  double time_sync_sigma_s = 0.005;
  // Per-target 3D localization uncertainty (model/calibration/depth error),
  // reported separately from the dynamic compensation residual.  This is an
  // uncalibrated prior from the ticket-05 synthetic fixture (pos p50 0.327 m /
  // p90 1.144 m) until real-robot calibration replaces it.
  double localization_sigma_m = 0.5;
  double min_prediction_z_m = 0.5;
};

struct CompensationInput
{
  Vec3d pos_map_capture;
  double capture_ts_s = 0.0;
  Vec3d vel_world;
  double vel_sigma_mps = 0.0;
  bool velocity_valid = false;
  bool velocity_preliminary = false;
  bool moving = false;
  double last_observation_ts_s = 0.0;
  double v_max_prior_mps = 5.0;
  double a_max_prior_mps2 = 3.0;
  // Camera intrinsics / image geometry at the publish timestamp (stabilized).
  PerceptionIntrinsics intrinsics;
  // map <- base_link at publish time, and the camera extrinsic.
  RigidTransform map_from_base_publish;
  RigidTransform base_from_camera;
  bool has_pose = false;
};

struct CompensationResult
{
  bool valid = false;
  bool predicted = false;
  // none | ego | ego_cv
  const char * comp_mode = "none";
  Vec3d pred_pos_map;
  Vec3d pred_pos_base_link;
  Vec3d pred_pos_camera;
  double pred_pixel_x = 0.0;
  double pred_pixel_y = 0.0;
  double residual_sigma_m = 0.0;
  double residual_px = 0.0;
  bool out_of_fov = false;
  bool budget_ok = false;
  bool predict_valid = false;
  double decay_factor = 1.0;
  double predict_valid_until_ts_s = 0.0;
  // solid | warn | hide | none
  const char * gate = "none";
  const char * omit_reason = "";
};

// Quaternion/rigid transform helpers (all inputs must be valid; invalid inputs
// return an invalid transform or false).
Quatd quat_multiply(const Quatd & a, const Quatd & b);
Quatd quat_normalize(const Quatd & q);
Quatd quat_inverse(const Quatd & q);
Quatd quat_from_euler_xyz(double roll, double pitch, double yaw);
Vec3d rotate_point(const Quatd & q, const Vec3d & p);
bool rigid_is_valid(const RigidTransform & transform);
RigidTransform rigid_compose(
  const RigidTransform & parent_from_child, const RigidTransform & child_from_grandchild);
RigidTransform rigid_inverse(const RigidTransform & transform);
Vec3d rigid_transform_point(const RigidTransform & transform, const Vec3d & point);
bool camera_from_pixel(
  const PerceptionIntrinsics & intrinsics, double u, double v, double depth_m, Vec3d & out);
bool pixel_from_camera(
  const PerceptionIntrinsics & intrinsics, const Vec3d & point, double & u, double & v);

// Publish/display-time compensation: ego pose + bounded constant-velocity
// target prediction (decay tau = 0.5 s, prediction stops after 1.0 s), residual
// uncertainty and the 2 px / 8 px / 0.2 m display gates.
CompensationResult compensate_target(
  const CompensationInput & input, const CompensationPolicy & policy, int64_t publish_ts_ns);

// Pure planar/map residual level: true when <= pos_budget_m.
bool compensation_budget_ok(double residual_sigma_m, const CompensationPolicy & policy);

const char * gate_name(bool out_of_fov, double residual_px, const CompensationPolicy & policy);
}  // namespace robot_webrtc::av
