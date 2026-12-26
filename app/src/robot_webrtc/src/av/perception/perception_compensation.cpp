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
#include "robot_webrtc/av/perception/perception_compensation.hpp"

#include <algorithm>
#include <cmath>

namespace robot_webrtc::av
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

bool finite(double v) {return std::isfinite(v);}
}  // namespace

Quatd quat_multiply(const Quatd & a, const Quatd & b)
{
  Quatd out;
  out.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
  out.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
  out.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
  out.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
  return out;
}

Quatd quat_normalize(const Quatd & q)
{
  const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (!(n > 1e-12)) {
    return Quatd{};
  }
  Quatd out;
  out.x = q.x / n;
  out.y = q.y / n;
  out.z = q.z / n;
  out.w = q.w / n;
  return out;
}

Quatd quat_inverse(const Quatd & q)
{
  Quatd out = q;
  out.x = -q.x;
  out.y = -q.y;
  out.z = -q.z;
  return out;
}

Quatd quat_from_euler_xyz(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll * 0.5);
  const double sr = std::sin(roll * 0.5);
  const double cp = std::cos(pitch * 0.5);
  const double sp = std::sin(pitch * 0.5);
  const double cy = std::cos(yaw * 0.5);
  const double sy = std::sin(yaw * 0.5);
  Quatd q;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  q.w = cr * cp * cy + sr * sp * sy;
  return quat_normalize(q);
}

Vec3d rotate_point(const Quatd & q, const Vec3d & p)
{
  // v' = q * (0, p) * q^-1, expanded without constructing intermediate quats.
  const double tx = 2.0 * (q.y * p.z - q.z * p.y);
  const double ty = 2.0 * (q.z * p.x - q.x * p.z);
  const double tz = 2.0 * (q.x * p.y - q.y * p.x);
  Vec3d out;
  out.x = p.x + q.w * tx + (q.y * tz - q.z * ty);
  out.y = p.y + q.w * ty + (q.z * tx - q.x * tz);
  out.z = p.z + q.w * tz + (q.x * ty - q.y * tx);
  return out;
}

bool rigid_is_valid(const RigidTransform & transform)
{
  return transform.valid &&
         finite(transform.translation.x) && finite(transform.translation.y) &&
         finite(transform.translation.z) &&
         finite(transform.rotation.x) && finite(transform.rotation.y) &&
         finite(transform.rotation.z) && finite(transform.rotation.w) &&
         std::abs(
    transform.rotation.x * transform.rotation.x +
    transform.rotation.y * transform.rotation.y +
    transform.rotation.z * transform.rotation.z +
    transform.rotation.w * transform.rotation.w - 1.0) < 1e-2;
}

RigidTransform rigid_compose(
  const RigidTransform & parent_from_child, const RigidTransform & child_from_grandchild)
{
  if (!rigid_is_valid(parent_from_child) || !rigid_is_valid(child_from_grandchild)) {
    return RigidTransform{};
  }
  RigidTransform out;
  out.valid = true;
  out.rotation = quat_normalize(
    quat_multiply(parent_from_child.rotation, child_from_grandchild.rotation));
  const Vec3d rotated = rotate_point(
    parent_from_child.rotation, child_from_grandchild.translation);
  out.translation.x = rotated.x + parent_from_child.translation.x;
  out.translation.y = rotated.y + parent_from_child.translation.y;
  out.translation.z = rotated.z + parent_from_child.translation.z;
  return out;
}

RigidTransform rigid_inverse(const RigidTransform & transform)
{
  if (!rigid_is_valid(transform)) {
    return RigidTransform{};
  }
  RigidTransform out;
  out.valid = true;
  out.rotation = quat_inverse(transform.rotation);
  const Vec3d neg{-transform.translation.x, -transform.translation.y,
    -transform.translation.z};
  out.translation = rotate_point(out.rotation, neg);
  return out;
}

Vec3d rigid_transform_point(const RigidTransform & transform, const Vec3d & point)
{
  if (!rigid_is_valid(transform)) {
    return Vec3d{};
  }
  const Vec3d rotated = rotate_point(transform.rotation, point);
  return Vec3d{
    rotated.x + transform.translation.x,
    rotated.y + transform.translation.y,
    rotated.z + transform.translation.z};
}

bool camera_from_pixel(
  const PerceptionIntrinsics & intrinsics, double u, double v, double depth_m, Vec3d & out)
{
  if (!intrinsics.valid || !(std::abs(intrinsics.fx) > 1e-9) ||
    !(std::abs(intrinsics.fy) > 1e-9) || !finite(u) || !finite(v) ||
    !finite(depth_m) || !(depth_m > 0.0))
  {
    return false;
  }
  out.x = (u - intrinsics.cx) * depth_m / intrinsics.fx;
  out.y = (v - intrinsics.cy) * depth_m / intrinsics.fy;
  out.z = depth_m;
  return true;
}

bool pixel_from_camera(
  const PerceptionIntrinsics & intrinsics, const Vec3d & point, double & u, double & v)
{
  if (!intrinsics.valid || !(std::abs(point.z) > 1e-9) || !finite(point.x) ||
    !finite(point.y) || !finite(point.z))
  {
    return false;
  }
  u = intrinsics.cx + intrinsics.fx * point.x / point.z;
  v = intrinsics.cy + intrinsics.fy * point.y / point.z;
  return finite(u) && finite(v);
}

bool compensation_budget_ok(double residual_sigma_m, const CompensationPolicy & policy)
{
  return finite(residual_sigma_m) && residual_sigma_m >= 0.0 &&
         residual_sigma_m <= policy.pos_budget_m;
}

const char * gate_name(bool out_of_fov, double residual_px, const CompensationPolicy & policy)
{
  if (out_of_fov) {
    return "hide";
  }
  if (!finite(residual_px) || residual_px > policy.hide_px) {
    return "hide";
  }
  if (residual_px <= policy.solid_px) {
    return "solid";
  }
  return "warn";
}

CompensationResult compensate_target(
  const CompensationInput & input, const CompensationPolicy & policy, int64_t publish_ts_ns)
{
  CompensationResult out;
  out.valid = true;
  out.pred_pos_map = input.pos_map_capture;
  const double publish_ts_s = static_cast<double>(publish_ts_ns) * 1e-9;
  const double position_ts_s = input.last_observation_ts_s > 0.0 ?
    input.last_observation_ts_s : input.capture_ts_s;
  const double delta_s = std::max(0.0, publish_ts_s - position_ts_s);
  const double age_s = std::max(0.0, publish_ts_s - input.last_observation_ts_s);

  const bool velocity_usable = input.velocity_valid || input.velocity_preliminary;
  double decay = 1.0;
  if (velocity_usable && policy.tau_decay_s > 0.0) {
    decay = std::exp(-age_s / policy.tau_decay_s);
  }
  const bool prediction_allowed = velocity_usable &&
    age_s <= policy.max_pred_age_s;
  // CV extrapolation only applies while the target is moving and within the
  // prediction age; below the moving threshold (or without usable velocity) the
  // position stays at the ego-only transform even if a small velocity exists.
  const bool use_cv = prediction_allowed && input.moving;
  const Vec3d v_eff = use_cv ?
    Vec3d{input.vel_world.x * decay, input.vel_world.y * decay,
    input.vel_world.z * decay} : Vec3d{};
  out.decay_factor = decay;
  out.predict_valid_until_ts_s =
    (input.last_observation_ts_s > 0.0 ? input.last_observation_ts_s : input.capture_ts_s) +
    policy.max_pred_age_s;
  out.predict_valid = prediction_allowed;

  if (input.has_pose && rigid_is_valid(input.map_from_base_publish) &&
    rigid_is_valid(input.base_from_camera))
  {
    out.pred_pos_map.x = input.pos_map_capture.x + v_eff.x * delta_s;
    out.pred_pos_map.y = input.pos_map_capture.y + v_eff.y * delta_s;
    out.pred_pos_map.z = input.pos_map_capture.z + v_eff.z * delta_s;
    out.predicted = use_cv;
    out.comp_mode = out.predicted ? "ego_cv" : "ego";

    const RigidTransform map_from_camera = rigid_compose(
      input.map_from_base_publish, input.base_from_camera);
    out.pred_pos_base_link = rigid_transform_point(
      rigid_inverse(input.map_from_base_publish), out.pred_pos_map);
    out.pred_pos_camera = rigid_transform_point(
      rigid_inverse(map_from_camera), out.pred_pos_map);
  } else {
    out.comp_mode = "none";
    out.predicted = false;
    out.pred_pos_base_link = Vec3d{};
    out.pred_pos_camera = Vec3d{};
  }

  // Residual compensation uncertainty = velocity error * dt + acceleration
  // term + ego/time-sync floors.  Model/localization error is tracked
  // separately by the caller and is not folded into this budget.
  const double speed_guess = use_cv ?
    std::sqrt(
    input.vel_world.x * input.vel_world.x +
    input.vel_world.y * input.vel_world.y +
    input.vel_world.z * input.vel_world.z) :
    (velocity_usable ? 0.0 : input.v_max_prior_mps);
  const double pred_horizon = std::max(
    0.0, publish_ts_s -
    (input.last_observation_ts_s > 0.0 ? input.last_observation_ts_s : input.capture_ts_s));
  double sigma_v = 0.0;
  if (use_cv) {
    sigma_v = std::max(0.0, input.vel_sigma_mps) *
      (input.velocity_preliminary ? 2.0 : 1.0);
  } else {
    // No usable displacement (or below the moving threshold): use the class
    // prior bound, not a measured velocity that is intentionally not applied.
    sigma_v = input.v_max_prior_mps;
  }
  const double term_v = sigma_v * pred_horizon;
  const double term_a = 0.5 * std::max(0.0, input.a_max_prior_mps2) *
    pred_horizon * pred_horizon;
  const double term_ego = policy.ego_pose_sigma_m;
  const double term_time = speed_guess * policy.time_sync_sigma_s;
  out.residual_sigma_m = std::sqrt(
    term_v * term_v + term_a * term_a + term_ego * term_ego + term_time * term_time);
  out.budget_ok = compensation_budget_ok(out.residual_sigma_m, policy);

  bool projected = false;
  double u = 0.0;
  double v = 0.0;
  if (out.comp_mode[0] != '\0' && input.has_pose) {
    projected = pixel_from_camera(input.intrinsics, out.pred_pos_camera, u, v);
  }
  const bool behind = !(out.pred_pos_camera.z > policy.min_prediction_z_m);
  out.out_of_fov = !projected || behind ||
    u < 0.0 || v < 0.0 ||
    u >= static_cast<double>(input.intrinsics.width) ||
    v >= static_cast<double>(input.intrinsics.height);
  out.pred_pixel_x = projected ? u : 0.0;
  out.pred_pixel_y = projected ? v : 0.0;
  const double focal = 0.5 * (input.intrinsics.fx + input.intrinsics.fy);
  const double z = std::max(0.1, out.pred_pos_camera.z);
  out.residual_px = (projected && input.intrinsics.valid) ?
    std::abs(focal / z) * out.residual_sigma_m : 1e9;

  if (!input.has_pose) {
    out.gate = "hide";
    out.omit_reason = "no_pose";
  } else if (!velocity_usable) {
    // Without a valid velocity a new/never-measured track is not drawn on the
    // live frame; map/list still receive the capture-time 3D position.
    out.gate = "hide";
    out.omit_reason = "no_velocity";
  } else if (!prediction_allowed) {
    out.gate = "hide";
    out.omit_reason = "stale";
  } else if (out.out_of_fov) {
    out.gate = "hide";
    out.omit_reason = "out_of_fov";
  } else {
    out.gate = gate_name(false, out.residual_px, policy);
    out.omit_reason = "";
  }
  return out;
}
}  // namespace robot_webrtc::av
